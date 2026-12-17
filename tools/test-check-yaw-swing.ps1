# Synthetic traces only. Does not access serial ports, CAN, or firmware.
$ErrorActionPreference = 'Stop'
$checker = Join-Path $PSScriptRoot 'check-yaw-swing.ps1'
$csv = [IO.Path]::GetTempFileName()
function Assert-Trace($Name, $Angles, $Expected, $BreakOnInput = $false,
                      $BreakOnGap = $false, $Wrap = $false) {
    $t = 0
    $rows = for ($i = 0; $i -lt $Angles.Count; $i++) {
        $a = $Angles[$i]
        if ($Wrap) { $a += 3.12; $a = [Math]::Atan2([Math]::Sin($a), [Math]::Cos($a)) }
        if ($i -eq 5 -and $BreakOnGap) { $t += 200 }
        $t += 10
        [pscustomobject]@{time_ms=$t; yaw_rad=$a.ToString('R', [cultureinfo]::InvariantCulture);
            stick_neutral=[int](!$BreakOnInput -or $i -ne 5)}
    }
    $rows | Export-Csv -NoTypeInformation -LiteralPath $csv
    $r = & $checker -Path $csv
    if ($r.Verdict -ne $Expected) { throw "${Name}: expected $Expected, got $($r.Verdict)" }
    Write-Output "PASS $Name"
}
try {
    $growth = @(0.0,0.05,-0.1,0.15,-0.20,0.25,-0.30,0.35,-0.40,0.45,-0.50)
    Assert-Trace 'growth' $growth 'GrowingSwingObserved'
    Assert-Trace 'growth across angle wrap' $growth 'GrowingSwingObserved' $false $false $true
    Assert-Trace 'interrupted by input' $growth 'InsufficientData' $true
    Assert-Trace 'interrupted by dropped samples' $growth 'InsufficientData' $false $true
    Assert-Trace 'constant swing' (@(0.2,-0.2)*6) 'NoGrowthPatternObserved'
    Assert-Trace 'decaying swing' @(-0.50,0.45,-0.4,0.35,-0.30,0.25,-0.2,0.15,-0.1,0.05) 'NoGrowthPatternObserved'
    Assert-Trace 'stationary noise' (@(0.003,-0.003)*12) 'InsufficientData'
    Assert-Trace 'monotonic drift' @(0.0,0.2,0.4,0.6,0.8,1.0) 'InsufficientData'
    foreach ($bad in @('0,NaN,1','0,0,2','-1,0,1')) {
        @('time_ms,yaw_rad,stick_neutral','0,0,1',$bad) | Set-Content -LiteralPath $csv
        $rejected = $false
        try { $null = & $checker -Path $csv } catch { $rejected = $true }
        if (!$rejected) { throw "Invalid row accepted: $bad" }
    }
    Write-Output 'PASS malformed and out-of-order inputs'
} finally {
    Remove-Item -LiteralPath $csv
}
