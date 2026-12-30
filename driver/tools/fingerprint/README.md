# Gaokun3 fingerprint board inventory

Run `python3 -I -B tools/fingerprint/board.py path/to/kernel.macho.adt` on an
archived UniXNU Apple device tree. Run the synthetic tests with
`python3 -I -B tools/fingerprint/test_board.py`. Both use the Python standard
library. Exit 0 means the inventory completed. Exit 2 indicates unavailable,
malformed or unsupported input. This tool has no device or driver interface.

The root must declare `huawei,gaokun3`, `qcom,sc8280xp` in that order, optionally
preceded by `K114cAP`. These identify the target board family of the file.
They do not identify a particular unit, production batch or fitted sensor.
Linux DTBs, DTS text and ACPI tables are outside this parser's input format.

`adt_markers` lists each recognized label once per status group. The parser
matches whole node names and individual NUL-terminated `compatible` entries,
ignoring ASCII case. A node name can end in `@` and a comma-separated list
of hexadecimal unit addresses. Recognized labels are `FTE7001`, `GDIX5125`
and, when neither ID appears on the node, `generic` for `fingerprint`,
`fingerprint-sensor` or `SPBA`. The entire path must have absent, `ok` or `okay`
status to enter the enabled group. Empty lists leave the hardware unknown.
GPIO property names, pin numbers, labels and driver strings carry no weight.

Optional arguments accept observations **already recorded on the same unit**.
The tool cannot check their origin. Supply each option at most once.
Use `--spba-hid` for an evaluated ACPI
`\_SB.SPBA._HID` value. Static strings from ASL or AML do not establish the
method's result. Use `--gpio61-62` for two bits in GPIO61, GPIO62 order.

| Recorded bits | Board profile | ACPI ID |
| --- | --- | --- |
| `01` | FocalTech | `FTE7001` |
| `10` | Goodix | `GDIX5125` |
| `00` or `11` | No profile selected | Unknown |

The mapping follows Gaokun3 Android's `fingerprint/Core.cpp` function
`profileFromStraps`. A consistent recorded observation yields a
`variant_hint` marked `reported`. Contradictory observations or conflicting
enabled IDs yield `conflict`. Declarations alone cannot select a variant.

Schema 2 uses fixed categories and presence flags. `recorded_evidence` says
which sources were supplied. The tool omits paths, serial numbers, unique
identifiers, raw GPIO bits and arbitrary strings, including on input errors.
The parser skips values in private subtrees.

## Interpreting a separate macOS capability check

Keep this board inventory alongside an independent LocalAuthentication
capability result. An OS capability result cannot identify the fitted module
or establish a binding to this board. A reported board profile cannot establish
OS availability. The physical sensor, driver binding and Touch ID stay
`unverified` here for every input. This script makes no macOS API calls and
does not request authentication.

## Check a tablet from Windows

Run Identify.ps1 on the target tablet. It only compares the complete hardware
IDs of present devices and reports one anonymous ACPI hint. The short forms
FTE7001 and GDIX5125 and their corresponding VEN and DEV forms follow
[Microsoft's ACPI identifier formats](https://learn.microsoft.com/en-gb/windows-hardware/drivers/bringup/device-management-namespace-objects).
A matching name is a board clue. It does not establish a working sensor or a
Touch ID pairing. Unknown, conflicting and unavailable results are distinct.

Run test_Identify.ps1 for the offline regression. It supplies mock devices,
including missing attributes, retired entries and ambiguous names.
