param(
    [Parameter(Mandatory = $true)]
    [string]$ExportDir,
    [Parameter(Mandatory = $true)]
    [string]$Manifest,
    [int]$Width = 1280,
    [int]$Height = 720,
    [int]$Crf = 25,
    [int]$Fps = 30,
    [int]$GopSeconds = 2,
    [double]$MaxSizeMB = 9.5
)

$ErrorActionPreference = "Stop"
$doc = Get-Content -Raw -Path $Manifest | ConvertFrom-Json
$gopFrames = [Math]::Max(1, $Fps * $GopSeconds)
$x264Params = "keyint=$gopFrames`:min-keyint=$gopFrames`:scenecut=0:bframes=0:repeat-headers=1:aud=1"

foreach ($run in $doc.runs) {
    $key = $run.key
    $slug = if ($run.slug) { $run.slug } else { "$key-$($run.exec_id)" }
    $fragDir = Join-Path $ExportDir ("raw_frags\" + $key)
    $segs = @(
        Get-ChildItem -Path $fragDir -Filter "seg_*.mp4" |
        Sort-Object {
            $digits = $_.BaseName -replace '\D', ''
            if ($digits) { [int]$digits } else { [int]::MaxValue }
        }, Name
    )
    if ($segs.Count -eq 0) {
        throw "No raw segments found in $fragDir"
    }

    $outPath = Join-Path $ExportDir ($slug + ".mp4")
    $inputs = @()
    $filters = @()
    for ($i = 0; $i -lt $segs.Count; $i++) {
        $inputs += @("-i", $segs[$i].FullName)
        $filters += "[$i`:v]scale=${Width}:${Height}:flags=lanczos,setsar=1,fps=${Fps}[v$i]"
    }
    $concatIn = (0..($segs.Count - 1) | ForEach-Object { "[v$_]" }) -join ""
    $fc = ($filters -join ";") + ";${concatIn}concat=n=$($segs.Count):v=1:a=0[vout]"

    $crfSchedule = @($Crf, ($Crf + 3), ($Crf + 6)) | Select-Object -Unique
    $finalSizeMB = $null
    $staged = $false

    foreach ($tryCrf in $crfSchedule) {
        $tmpPath = Join-Path $ExportDir (".$slug.$PID.tmp.mp4")
        if (Test-Path $tmpPath) { Remove-Item -Force $tmpPath }
        Write-Host "Stitching $key ($($segs.Count) segments, CRF=$tryCrf) -> $outPath ..."
        try {
            & ffmpeg -nostdin -y -hide_banner -loglevel error @inputs -filter_complex $fc -map "[vout]" `
                -c:v libx264 -preset medium -crf $tryCrf -pix_fmt yuv420p `
                -x264-params $x264Params -movflags +faststart $tmpPath
            if ($LASTEXITCODE -ne 0) {
                throw "ffmpeg failed for $key (exit $LASTEXITCODE)"
            }
            $finalSizeMB = [math]::Round((Get-Item $tmpPath).Length / 1MB, 2)
            if ($finalSizeMB -le $MaxSizeMB) {
                Move-Item -Force -Path $tmpPath -Destination $outPath
                $staged = $true
                break
            }
            Write-Warning "$key at CRF=$tryCrf is $finalSizeMB MB (> $MaxSizeMB MB target); retrying higher CRF."
        }
        finally {
            if (Test-Path $tmpPath) { Remove-Item -Force $tmpPath }
        }
    }

    if (-not $staged) {
        throw "$outPath remained $finalSizeMB MB (> $MaxSizeMB MB cap) after CRF retries ($($crfSchedule -join ',')); lower resolution or raise -Crf."
    }
    Write-Host "  -> $outPath ($finalSizeMB MB)"
}
