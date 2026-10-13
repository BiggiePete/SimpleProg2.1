# Parse flash-trace.log: decode every DAP_Transfer TX/RX pair and flag any
# response shorter than its own count byte promises.
$raw = Get-Content 'flash-trace.log' | ForEach-Object { $_ -replace "`e\[[0-9;]*m", "" }

function Parse-Hex([string]$s) {
    ($s -split ',' | ForEach-Object { [Convert]::ToByte($_.Trim(), 16) })
}

$tx = $null; $txLine = 0
$bad = @(); $pairs = 0
for ($i = 0; $i -lt $raw.Count; $i++) {
    $l = $raw[$i]
    if ($l -match 'Transmit buffer: \[([0-9A-Fa-f, ]+?)\]') {
        $tx = Parse-Hex $matches[1]; $txLine = $i + 1
    }
    elseif ($l -match 'Receive buffer: \[([0-9A-Fa-f, ]+?)\]' -and $tx) {
        $rx = Parse-Hex $matches[1]
        $txOff = 0
        # TX may carry a leading 0x00; RX starts with the command byte.
        if ($tx.Count -ge 2 -and $tx[0] -eq 0 -and $rx[0] -eq $tx[1]) { $txOff = 1 }
        if ($tx.Count -gt $txOff -and $tx[$txOff] -eq 5 -and $rx[0] -eq 5) {
            $pairs++
            $reqCount = $tx[$txOff + 2]
            $p = $txOff + 3
            $reads = 0
            $readsInCount = -1
            for ($k = 0; $k -lt $reqCount -and $p -lt $tx.Count; $k++) {
                $rq = $tx[$p]; $p++
                $isRead = ($rq -band 2) -ne 0
                $isMatch = ($rq -band 0x10) -ne 0
                if ($isRead -and -not $isMatch) {
                    $reads++
                    if ($readsInCount -lt 0 -and $k -ge $rx[1]) { $readsInCount = $reads - 1 }
                }
                if ((-not $isRead) -or $isMatch) { $p += 4 }
            }
            if ($readsInCount -lt 0) { $readsInCount = $reads }
            $words = [Math]::Floor(($rx.Count - 3) / 4)
            if (($rx.Count - 3) -band 3) {
                $bad += "L$txLine RX len $($rx.Count): not 3+4n  TX=[$($tx -join ',')] RX=[$($rx -join ',')]"
            }
            elseif ($words -lt $readsInCount) {
                $bad += "L$txLine SHORT: reply claims count=$($rx[1]) with $words words, $($readsInCount) expected  TX=[$($tx -join ',')] RX=[$($rx -join ',')]"
            }
        }
        $tx = $null
    }
}
"Transfer pairs: $pairs; suspicious: $($bad.Count)"
$bad | Select-Object -First 10
