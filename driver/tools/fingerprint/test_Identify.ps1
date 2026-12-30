# Offline host tests. Run this file, never Identify.ps1 directly, for testing.
Set-StrictMode -Version Latest
$ErrorActionPreference = 'Stop'
Import-Module Microsoft.PowerShell.Utility
$PSModuleAutoLoadingPreference = 'None'
$target = [IO.Path]::Combine($PSScriptRoot, 'Identify.ps1')

# Refuse unexpected commands (including qualified or dynamic CIM calls) before
# running the sibling script. The only query resolves to the local mock below.
$tokens = $parseErrors = $null
$ast = [Management.Automation.Language.Parser]::ParseFile($target, [ref]$tokens, [ref]$parseErrors)
if ($parseErrors.Count) { throw 'Helper failed to parse.' }
$commands = $ast.FindAll({ param($node) $node -is [Management.Automation.Language.CommandAst] }, $true)
foreach ($command in $commands) {
    if ($command.GetCommandName() -notin 'Get-CimInstance', 'Write-Output') {
        throw 'Unexpected command in helper. Review the offline mock before running.'
    }
}

function Get-CimInstance {
    [CmdletBinding()]
    param([string]$ClassName, [string]$Filter, [string[]]$Property)
    $fixture.Calls++
    $fixture.Valid = $ClassName -ceq 'Win32_PnPEntity' -and
        $Filter -ceq 'Present = TRUE' -and $Property.Count -eq 2 -and
        $Property -ccontains 'HardwareID' -and $Property -ccontains 'Present' -and
        $PSBoundParameters['ErrorAction'] -eq 'Stop'
    if ($fixture.Mode -in 'noise', 'noisyFailure') {
        $DebugPreference = 'Continue'
        $fixture.Valid = $fixture.Valid -and $ProgressPreference -eq 'SilentlyContinue'
        Write-Warning 'MOCK_WARNING'
        Write-Information 'MOCK_INFORMATION' -InformationAction Continue
        Write-Host 'MOCK_HOST'
        Write-Verbose 'MOCK_VERBOSE' -Verbose
        Write-Debug 'MOCK_DEBUG'
    }
    $fixture.Rows
    if ($fixture.Mode -in 'throw', 'noisyFailure') { throw 'MOCK_PRIVATE_ERROR' }
    if ($fixture.Mode -eq 'error') { Write-Error 'MOCK_PROVIDER_ERROR' }
    if ($fixture.Mode -eq 'continue') { Write-Error 'MOCK_FORCED_ERROR' -ErrorAction Continue }
}
if ((Get-Command Get-CimInstance).CommandType -ne 'Function') { throw 'Mock unavailable.' }

function New-Row($Id, $Present = $true) {
    [pscustomobject]@{ HardwareID = $Id; Present = $Present }
}

$passed = 0
function Test-Hint([string]$Name, [string]$Expected, [object[]]$Rows = @(), [string]$Mode = 'normal') {
    $fixture = @{ Calls = 0; Valid = $false; Rows = $Rows; Mode = $Mode }
    $result = @(& $target *>&1)
    $code = $LASTEXITCODE
    $expectedCode = if ($Expected -eq 'unavailable') { 2 } else { 0 }
    if ($fixture.Calls -ne 1 -or -not $fixture.Valid) { throw "$Name - unexpected query" }
    if ($code -ne $expectedCode -or $result.Count -ne 1 -or $result[0] -isnot [string] -or
        -not [string]::Equals($result[0], "acpi_hint=$Expected", [StringComparison]::Ordinal)) {
        throw "$Name - unexpected summary, stream count or exit code"
    }
    $script:passed++
}

$fte = 'ACPI\FTE7001'
$gdix = 'ACPI\GDIX5125'
$longFte = 'ACPI\VEN_FTE&DEV_7001'
$longGdix = 'ACPI\VEN_GDIX&DEV_5125'
Test-Hint 'empty enumeration' 'unknown'
Test-Hint 'missing fields' 'unknown' @(
    $null
    [pscustomobject]@{}
    [pscustomobject]@{ HardwareID = $fte }
    [pscustomobject]@{ Present = $true }
    (New-Row $null)
    (New-Row @())
)
Test-Hint 'missing fields beside valid row' 'GDIX5125' @([pscustomobject]@{}, (New-Row $gdix))
Test-Hint 'scalar ID' 'FTE7001' (New-Row $fte)
Test-Hint 'ID list and mixed case' 'GDIX5125' (New-Row @($null, 'OTHER', 'acpi\GdIx5125'))
Test-Hint 'case-insensitive duplicates' 'FTE7001' @((New-Row @($fte, $fte)), (New-Row 'acpi\fte7001'))
Test-Hint 'stale row only' 'unknown' (New-Row $gdix $false)
Test-Hint 'stale row cannot conflict' 'FTE7001' @((New-Row $gdix $false), (New-Row $fte))
Test-Hint 'nonboolean presence' 'unknown' @(
    (New-Row $fte $null)
    (New-Row $fte 'true')
    (New-Row $gdix 1)
    (New-Row $gdix @($true))
)
Test-Hint 'conflict in one row' 'conflict' (New-Row @($gdix, $fte))
Test-Hint 'conflict across rows' 'conflict' @((New-Row $fte), (New-Row $gdix))
Test-Hint 'unrelated fields ignored' 'unknown' ([pscustomobject]@{
    Present = $true; HardwareID = 'OTHER'; DeviceID = $fte; CompatibleID = @($gdix)
    Name = $gdix; PNPDeviceID = $fte; Caption = 'MOCK_LABEL'
})
Test-Hint 'long FTE alone' 'FTE7001' (New-Row $longFte)
Test-Hint 'long GDIX alone' 'GDIX5125' (New-Row $longGdix)
Test-Hint 'mixed case long FTE' 'FTE7001' (New-Row 'acPi\Ven_Fte&DeV_7001')
Test-Hint 'lowercase long GDIX' 'GDIX5125' (New-Row 'acpi\ven_gdix&dev_5125')
Test-Hint 'repeated long ID' 'FTE7001' (New-Row @($longFte, $longFte))
Test-Hint 'both formats same model' 'GDIX5125' (New-Row @($longGdix, $gdix))
Test-Hint 'both formats across rows' 'FTE7001' @((New-Row $fte), (New-Row $longFte))
Test-Hint 'CIM string array with unrelated IDs' 'GDIX5125' (New-Row ([string[]]@(
    'ACPI\VEN_GDIX&DEV_5125&REV_0001', $longGdix, 'acpi\gdix5125', '*GDIX5125'
)))
Test-Hint 'conflicting long IDs' 'conflict' (New-Row @($longFte, $longGdix))
Test-Hint 'short and long conflict' 'conflict' @((New-Row $gdix), (New-Row $longFte))
Test-Hint 'long and short conflict' 'conflict' (New-Row @($longGdix, $fte))
Test-Hint 'stale long ID' 'GDIX5125' @((New-Row $longFte $false), (New-Row $longGdix))
Test-Hint 'invalid long ID types' 'unknown' @(
    (New-Row $longGdix 'true')
    (New-Row $longFte 1)
    (New-Row @($null, $false, 123, @($longFte), [pscustomobject]@{ Value = $longGdix }))
)
Test-Hint 'strict mode valid long ID next to missing fields' 'FTE7001' @(
    [pscustomobject]@{ HardwareID = $longGdix }
    [pscustomobject]@{ Present = $true }
    (New-Row @($null, $longFte, 1))
)
Test-Hint 'no inferred suffixes or instance paths' 'unknown' (New-Row @(
    "$longFte&REV_0001", "$longGdix&SUBSYS_12345678", "$longGdix\MOCK_INSTANCE", "$longFte*",
    'ACPI\VEN_GDIX&DEV_51250', 'ACPI\VEN_FTE&DEV_07001', 'ACPI\VEN_FTE&DEV_7001&'
))
Test-Hint 'no escaped or interpolated IDs' 'unknown' (New-Row @(
    'ACPI\\VEN_FTE&DEV_7001', 'ACPI\VEN_FTE&amp;DEV_7001', 'ACPI\VEN_GDIX%26DEV_5125',
    'ACPI\VEN_FTE`&DEV_7001', 'ACPI\VEN_GDIX\&DEV_5125', 'ACPI\VEN_FTE&DEV_7001\n',
    "`t$longFte", "$longGdix`n", "$longFte`r`n", "$longGdix`0", "ACPI\VEN_FTE`0&DEV_7001",
    ('ACPI\VEN_GD' + [char]0x0131 + 'X&DEV_5125')
))
Test-Hint 'diagnostics with long IDs' 'conflict' (New-Row @($longFte, $longGdix)) 'noise'
Test-Hint 'diagnostics without match' 'unknown' (New-Row 'OTHER') 'noise'
Test-Hint 'diagnostics and late failure' 'unavailable' (New-Row $longGdix) 'noisyFailure'
Test-Hint 'malformed or ambiguous strings' 'unknown' (New-Row @(
    'FTE7001', '*FTE7001', 'USB\GDIX5125', 'ROOT\ACPI\FTE7001', 'ACPI\GDIX5125\MOCK_INSTANCE',
    'ACPI\GDIX51250', 'ACPI\FTE7001&REV_0001', 'ACPI\VEN_FTE&DEV_5125', 'ACPI\VEN_GDIX&DEV_7001',
    'ACPI\GDIX', '5125', 'ACPI/FTE7001', " $fte", "$gdix ", "$fte`n", "$gdix`r`n",
    "$fte`0", ('ACPI\GD' + [char]0x0131 + 'X5125')
))
Test-Hint 'nonstring values' 'unknown' (New-Row @(123, $true, [pscustomobject]@{ Value = $fte }, @($gdix)))
Test-Hint 'diagnostics suppressed' 'FTE7001' (New-Row $fte) 'noise'
Test-Hint 'query exception' 'unavailable' @() 'throw'
Test-Hint 'late exception' 'unavailable' (New-Row $gdix) 'throw'
Test-Hint 'late write-error' 'unavailable' (New-Row $fte) 'error'
Test-Hint 'nonterminating error after match' 'unavailable' (New-Row $gdix) 'continue'
Test-Hint 'error after conflict' 'unavailable' (New-Row @($fte, $gdix)) 'throw'
Test-Hint 'recovery after error' 'FTE7001' (New-Row $fte)
Write-Output "PASS $passed offline cases (one mocked CIM query per case)"
exit 0
