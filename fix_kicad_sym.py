import sys

def fix_kicad_sym_file(input_path, output_path):
    with open(input_path, 'r', encoding='utf-8') as f:
        lines = f.readlines()

    fixed_lines = []
    paren_stack = []
    for line in lines:
        # Remove trailing whitespace
        line = line.rstrip()
        # Count parentheses
        open_count = line.count('(')
        close_count = line.count(')')
        # Add line to output
        fixed_lines.append(line)
        # Track parentheses
        for char in line:
            if char == '(':
                paren_stack.append('(')
            elif char == ')':
                if paren_stack:
                    paren_stack.pop()
                else:
                    # Unmatched closing parenthesis, remove it
                    fixed_lines[-1] = fixed_lines[-1].replace(')', '', 1)

    # Add missing closing parentheses at the end
    while paren_stack:
        fixed_lines.append(')')
        paren_stack.pop()

    # Write the fixed file
    with open(output_path, 'w', encoding='utf-8') as f:
        for line in fixed_lines:
            f.write(line + '\n')

if __name__ == "__main__":
    if len(sys.argv) != 3:
        print("Usage: python fix_kicad_sym.py input.kicad_sym output.kicad_sym")
    else:
        fix_kicad_sym_file(sys.argv[1], sys.argv[2])
        print("Done. Fixed file written to", sys.argv[2])