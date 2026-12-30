# Read-only tablet Windows helper. Never request a sample or emit instance IDs.
$ErrorActionPreference = 'Stop'
$ProgressPreference = 'SilentlyContinue'
try {
    # Treat each ACPI hardware ID as an opaque string, without stripping suffixes.
    $known = [Collections.Generic.Dictionary[string,string]]::new([StringComparer]::OrdinalIgnoreCase)
    $known['ACPI\FTE7001'] = 'FTE7001'
    $known['ACPI\VEN_FTE&DEV_7001'] = 'FTE7001'
    $known['ACPI\GDIX5125'] = 'GDIX5125'
    $known['ACPI\VEN_GDIX&DEV_5125'] = 'GDIX5125'
    $ids = @{}
    # Buffer the complete query so an error after a match cannot publish a hint.
    $devices = Get-CimInstance -ClassName Win32_PnPEntity -Filter 'Present = TRUE' `
        -Property HardwareID, Present -ErrorAction Stop 2>&1 3>$null 4>$null 5>$null 6>$null
    foreach ($device in $devices) {
        # Catch a provider that sent a nonterminating error despite -ErrorAction Stop.
        if ($device -is [Management.Automation.ErrorRecord]) { throw 'CIM query failed' }
        if ($null -eq $device) { continue }
        # Missing properties are possible even under a caller's strict mode.
        $present = $device.PSObject.Properties['Present']
        $hardware = $device.PSObject.Properties['HardwareID']
        if ($null -eq $present -or $null -eq $hardware) { continue }
        if ($present.Value -isnot [bool] -or -not $present.Value) { continue }
        foreach ($value in $hardware.Value) {
            if ($value -isnot [string] -or $value -cmatch '[^\x00-\x7F]') { continue }
            if ($known.ContainsKey($value)) { $ids[$known[$value]] = $true }
        }
    }
    if ($ids.Count -eq 1) { Write-Output ('acpi_hint=' + @($ids.Keys)[0]) }
    elseif ($ids.Count -gt 1) { Write-Output 'acpi_hint=conflict' }
    else { Write-Output 'acpi_hint=unknown' }
} catch {
    Write-Output 'acpi_hint=unavailable'
    exit 2
}
exit 0
