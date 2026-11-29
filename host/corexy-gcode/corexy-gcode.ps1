[CmdletBinding()]
param(
    [ValidateSet('Preview', 'Status', 'Plot')]
    [string]$Mode = 'Preview',
    [string]$GCode,
    [ValidatePattern('(?i)^COM[1-9][0-9]*$')]
    [string]$Port,
    [decimal]$OffsetX = 0,
    [decimal]$OffsetY = 0,
    [ValidateRange(0, 1)]
    [double]$SimplifyMm = 0.15,
    [ValidateRange(500, 2500)]
    [int]$PenUpUs,
    [ValidateRange(500, 2500)]
    [int]$PenDownUs,
    [ValidateRange(320, 5000)]
    [int]$ServoSettleMs = 320
)

$ErrorActionPreference = 'Stop'
Import-Module (Join-Path $PSScriptRoot 'CoreXY.GCode.psm1') -Force -DisableNameChecking

if ($Mode -ne 'Preview' -and !$Port) { throw 'Specify -Port COMx for Status or Plot.' }
if ($Mode -eq 'Plot' -and (!$PenUpUs -or !$PenDownUs)) {
    throw 'Supply the measured -PenUpUs and -PenDownUs for the installed pen.'
}

if ($Mode -ne 'Status') {
    if (!$GCode) { $GCode = Join-Path $PSScriptRoot 'stroke-order-shi.gcode' }
    $operations = @(Read-StrokeOrderGCode (Get-Content -LiteralPath $GCode -Encoding UTF8))
    $fullPlan = @(New-CoreXYPlan $operations $OffsetX $OffsetY 0)
    $plan = @(New-CoreXYPlan $operations $OffsetX $OffsetY $SimplifyMm)
    $originalMoves = @($fullPlan | Where-Object Kind -eq 'Move')
    $moves = @($plan | Where-Object Kind -eq 'Move')
    $strokes = @($plan | Where-Object Kind -eq 'Down').Count
    $xs = $originalMoves.X | Measure-Object -Minimum -Maximum
    $ys = $originalMoves.Y | Measure-Object -Minimum -Maximum
    Write-Host "$strokes strokes, $($moves.Count)/$($originalMoves.Count) XY moves, simplify=$SimplifyMm mm"
    Write-Host "Machine bounds: X $($xs.Minimum)..$($xs.Maximum) mm, Y $($ys.Minimum)..$($ys.Maximum) mm"
}

if ($Mode -eq 'Preview') {
    foreach ($op in $plan) {
        $command = switch ($op.Kind) {
            'Move' { $op.Command }
            'Up' { 'TU' }
            'Down' { 'TD' }
            'Wait' { "WAIT $($op.Milliseconds) ms" }
        }
        Write-Output ('L{0,-3} {1}' -f $op.Line, $command)
    }
    return
}

$serial = Open-CoreXYPort $Port
try {
    $status = Get-CoreXYStatus $serial
    $status | Format-List | Out-Host
    if ($Mode -eq 'Plot') {
        Assert-CoreXYReady $status $fullPlan $PenUpUs $PenDownUs
        Invoke-CoreXYPlot $serial $plan $status $ServoSettleMs
        Write-Host 'Plot complete. Pen up.'
    }
} finally {
    $serial.Dispose()
}
