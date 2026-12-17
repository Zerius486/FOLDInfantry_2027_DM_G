# Offline only. CSV: time_ms,yaw_rad,stick_neutral (0 or 1). Use a single
# angle source; adjacent valid samples must differ by less than pi radians.
# Only use intervals with fixed chassis, unchanged mode, no mouse commands
# and no external contact. This detects a pattern, not closed-loop stability.
[CmdletBinding()]
param(
    [Parameter(Mandatory)][string]$Path,
    [ValidateRange(0.000001, 3.14)][double]$ResolutionRad = 0.02,
    [ValidateRange(1, 10000)][int]$MaxGapMs = 100
)
$ErrorActionPreference = 'Stop'
function Read-Number([string]$Text, [string]$Column, [int]$Line) {
    $v = 0.0
    if (![double]::TryParse($Text, [Globalization.NumberStyles]::Float,
        [Globalization.CultureInfo]::InvariantCulture, [ref]$v) -or
        [double]::IsNaN($v) -or [double]::IsInfinity($v)) {
        throw "Invalid $Column on row $Line"
    }
    return $v
}

$prevTime = $null
$active = $false
$tested = 0
$firstDetected = $null
$row = 1
$swings = New-Object 'System.Collections.Generic.Queue[double]'
Import-Csv -LiteralPath $Path | ForEach-Object {
    $row++
    $t = Read-Number $_.time_ms 'time_ms' $row
    $raw = Read-Number $_.yaw_rad 'yaw_rad' $row
    if ($_.stick_neutral -notin @('0','1')) { throw "Invalid stick_neutral on row $row" }
    if ($null -ne $prevTime) {
        if ($t -le $prevTime) { throw "Non-increasing time_ms on row $row" }
        if ($t - $prevTime -gt $MaxGapMs) { $active = $false }
    }
    $prevTime = $t
    if ($_.stick_neutral -eq '0') { $active = $false; return }
    if (!$active) {
        $active = $true; $oldRaw = $raw; $angle = 0.0; $extreme = 0.0
        $direction = 0; $lastTurn = $null; $swings.Clear()
        return
    }
    $d = $raw - $oldRaw; $oldRaw = $raw
    $angle += [Math]::Atan2([Math]::Sin($d), [Math]::Cos($d))
    if (!$direction) {
        if ([Math]::Abs($angle) -ge $ResolutionRad) {
            $direction = [Math]::Sign($angle); $extreme = $angle
        }
        return
    }
    if ($direction * ($angle - $extreme) -ge 0.0) { $extreme = $angle; return }
    if ($direction * ($extreme - $angle) -lt $ResolutionRad) { return }

    # Only count excursions between confirmed reversals (not partial endpoints).
    if ($null -ne $lastTurn) {
        $swings.Enqueue([Math]::Abs($extreme - $lastTurn))
        if ($swings.Count -gt 6) { [void]$swings.Dequeue() }
        if ($swings.Count -eq 6) {
            $tested++; $s = $swings.ToArray(); $growth = $true
            for ($i = 2; $i -lt 6; $i++) {
                if ($s[$i] - $s[$i-2] -lt $ResolutionRad) { $growth = $false }
            }
            if ($growth -and $null -eq $firstDetected) { $firstDetected = $t }
        }
    }
    $lastTurn = $extreme; $extreme = $angle; $direction = -$direction
}
$verdict = if ($null -ne $firstDetected) { 'GrowingSwingObserved' }
           elseif ($tested) { 'NoGrowthPatternObserved' } else { 'InsufficientData' }
[pscustomobject]@{Verdict=$verdict; FirstDetectionMs=$firstDetected; WindowsChecked=$tested}
