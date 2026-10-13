//! Regression test: the exact DAP_Transfer batch probe-rs sent during a
//! STM32L471 chip erase, captured from the device log as
//! `[DAP] c=05 n=28 g=6 d=060103`.
//!
//! The batch has six items — five AP writes and one AP read — and the read
//! is *posted*: its result only becomes available through the trailing
//! RDBUFF flush that ends the batch. Before the fix, the response to this
//! batch was `[05 06 01]` — transfer count and OK ack but *no data word* —
//! and probe-rs aborted the session with "Not enough data in response from
//! probe". The response must carry the word, and the session must stay in
//! sync afterwards.

use std::collections::VecDeque;
use std::sync::{Arc, Mutex};

use rust_dap::{
    ActivePort, CmsisDap, ConnectPort, DapCapabilities, DapConfig, DapError, DapTransport,
    SwdRequest, SwjPins,
};
use usb_device::bus::{PollResult, UsbBus, UsbBusAllocator};
use usb_device::device::{UsbDeviceBuilder, UsbVidPid};
use usb_device::endpoint::{EndpointAddress, EndpointType};
use usb_device::{Result as UsbResult, UsbDirection, UsbError};

const MPS: usize = 64;

// ---- controllable mock USB bus ----

#[derive(Default)]
struct BusState {
    /// OUT packets waiting to be read by the firmware (host → device).
    out_queue: VecDeque<Vec<u8>>,
    /// IN packets the firmware has written (device → host), in order.
    in_sent: Vec<Vec<u8>>,
    ep_counter: u8,
}

#[derive(Clone)]
struct MockBus {
    state: Arc<Mutex<BusState>>,
}

impl MockBus {
    fn new(state: Arc<Mutex<BusState>>) -> Self {
        Self { state }
    }
}

impl UsbBus for MockBus {
    fn alloc_ep(
        &mut self,
        ep_dir: UsbDirection,
        _ep_addr: Option<EndpointAddress>,
        _ep_type: EndpointType,
        _max_packet_size: u16,
        _interval: u8,
    ) -> UsbResult<EndpointAddress> {
        let mut s = self.state.lock().unwrap();
        let idx = s.ep_counter as usize;
        s.ep_counter += 1;
        Ok(EndpointAddress::from_parts(idx, ep_dir))
    }
    fn enable(&mut self) {}
    fn reset(&self) {}
    fn set_device_address(&self, _addr: u8) {}
    fn write(&self, ep_addr: EndpointAddress, buf: &[u8]) -> UsbResult<usize> {
        if ep_addr.is_in() {
            let mut s = self.state.lock().unwrap();
            s.in_sent.push(buf.to_vec());
        }
        Ok(buf.len())
    }
    fn read(&self, ep_addr: EndpointAddress, buf: &mut [u8]) -> UsbResult<usize> {
        if ep_addr.is_out() {
            let mut s = self.state.lock().unwrap();
            if let Some(pkt) = s.out_queue.pop_front() {
                buf[..pkt.len()].copy_from_slice(&pkt);
                return Ok(pkt.len());
            }
        }
        Err(UsbError::WouldBlock)
    }
    fn set_stalled(&self, _ep_addr: EndpointAddress, _stalled: bool) {}
    fn is_stalled(&self, _ep_addr: EndpointAddress) -> bool {
        false
    }
    fn suspend(&self) {}
    fn resume(&self) {}
    fn poll(&self) -> PollResult {
        PollResult::None
    }
}

// ---- scripted SWD transport ----

/// Plays back a fixed sequence of SWD transfer results (FIFO); anything the
/// dispatcher asks for beyond the script returns OK with data zero.
struct ScriptedTransport {
    results: VecDeque<Result<u32, DapError>>,
    wire_log: Vec<SwdRequest>,
}

impl ScriptedTransport {
    fn new(results: &[Result<u32, DapError>]) -> Self {
        let mut scripted = VecDeque::new();
        for r in results {
            scripted.push_back(clone_result(r));
        }
        Self {
            results: scripted,
            wire_log: Vec::new(),
        }
    }
}

fn clone_result(r: &Result<u32, DapError>) -> Result<u32, DapError> {
    match r {
        Ok(v) => Ok(*v),
        Err(DapError::SwdError(e)) => Err(DapError::SwdError(*e)),
        Err(DapError::ExceedRetryCount) => Err(DapError::ExceedRetryCount),
        Err(_) => Err(DapError::InternalError),
    }
}

impl DapTransport for ScriptedTransport {
    fn capabilities(&self) -> DapCapabilities {
        DapCapabilities::SWD
    }
    fn connect(&mut self, _port: ConnectPort, _config: &DapConfig) -> Result<ActivePort, DapError> {
        Ok(ActivePort::Swd)
    }
    fn disconnect(&mut self, _config: &DapConfig) -> Result<(), DapError> {
        Ok(())
    }
    fn swj_sequence(
        &mut self,
        _config: &DapConfig,
        _count: usize,
        _data: &[u8],
    ) -> Result<(), DapError> {
        Ok(())
    }
    fn swj_pins(
        &mut self,
        _config: &DapConfig,
        _output: SwjPins,
        _select: SwjPins,
        _wait_us: u32,
    ) -> Result<SwjPins, DapError> {
        Ok(SwjPins::empty())
    }
    fn swj_clock(&mut self, _config: &mut DapConfig, _frequency_hz: u32) -> Result<(), DapError> {
        Ok(())
    }
    fn swd_transfer(
        &mut self,
        _config: &DapConfig,
        request: SwdRequest,
        _data: u32,
    ) -> Result<u32, DapError> {
        self.wire_log.push(request);
        self.results.pop_front().unwrap_or(Ok(0))
    }
}

/// The captured erase batch: `[dap_index, count, 5 × (req byte + data word),
/// AP read]` — 28 bytes, matching `c=05 n=28` in the capture.
const ERASE_BATCH: &[u8] = &[
    0x00, 0x06, // dap_index = 0, six transfers
    0x05, 0x00, 0x00, 0x00, 0x00, // AP write (TAR) + data
    0x0d, 0x00, 0x00, 0x00, 0x00, // AP write (DRW) + data
    0x05, 0x00, 0x00, 0x00, 0x00, // AP write (TAR) + data
    0x0d, 0x00, 0x00, 0x00, 0x00, // AP write (DRW) + data
    0x05, 0x00, 0x00, 0x00, 0x00, // AP write (DRW) + data
    0x0f, // AP read — posted; flushed via RDBUFF below
];

#[test]
fn captured_erase_batch_includes_read_data_word() {
    let state = Arc::new(Mutex::new(BusState::default()));
    let alloc = UsbBusAllocator::new(MockBus::new(state.clone()));
    let mut dap: CmsisDap<'_, MockBus, ScriptedTransport, MPS> = CmsisDap::new(
        &alloc,
        ScriptedTransport::new(&[
            Ok(0),            // five writes…
            Ok(0),            //
            Ok(0),            //
            Ok(0),            //
            Ok(0),            //
            Ok(0),            // posted AP read issued
            Ok(0x0003_0003),  // RDBUFF returns the posted word (captured value)
        ]),
        DapConfig::default(),
    );
    // Finalize the allocator so the endpoints become usable (see
    // session_wedge.rs); we drive `process()` directly.
    let _usb_dev = UsbDeviceBuilder::new(&alloc, UsbVidPid(0x6666, 0x4444)).build();

    // DAP_Connect(SWD) so transfers are accepted.
    {
        let mut s = state.lock().unwrap();
        s.out_queue.push_back(vec![0x02, 0x01]);
    }
    dap.process().unwrap();

    // The captured batch.
    let mut packet = vec![0x05];
    packet.extend_from_slice(ERASE_BATCH);
    {
        let mut s = state.lock().unwrap();
        s.out_queue.push_back(packet);
    }
    dap.process().unwrap();

    // A follow-up DAP_Info(PacketSize): proves the session is still in sync
    // after the batch (no stale bytes left over).
    {
        let mut s = state.lock().unwrap();
        s.out_queue.push_back(vec![0x00, 0xff]);
    }
    dap.process().unwrap();

    let sent = state.lock().unwrap().in_sent.clone();
    assert_eq!(sent[0], vec![0x02, 0x01], "DAP_Connect(SWD) response");
    assert_eq!(
        sent[1],
        vec![0x05, 0x06, 0x01, 0x03, 0x00, 0x03, 0x00],
        "the six-transfer erase batch must return count=6, OK ack, and the \
         posted AP-read word 0x00030003 (got {0:02x?})",
        sent[1]
    );
    assert_eq!(
        sent[2],
        vec![0x00, 0x02, MPS as u8, 0x00],
        "a follow-up command must still be serviced cleanly"
    );

    // On the wire the word arrives through the trailing RDBUFF flush.
    let transport = dap.transport();
    assert_eq!(
        transport.wire_log.len(),
        7,
        "five writes + posted AP read + RDBUFF flush"
    );
    assert!(
        transport.wire_log[6].contains(SwdRequest::RDBUFF),
        "the final wire transfer must be the RDBUFF flush (got {:?})",
        transport.wire_log[6]
    );
}
