param([string]$EnvDir = "$env:LOCALAPPDATA\me332-tools")
$ErrorActionPreference = 'Stop'
if (-not (Test-Path -LiteralPath "$EnvDir\Scripts\python.exe")) {
    python -m venv $EnvDir
    if ($LASTEXITCODE) { throw 'Virtual environment creation failed' }
}
& "$EnvDir\Scripts\python.exe" -m pip install -r "$PSScriptRoot\requirements.txt"
if ($LASTEXITCODE) { throw 'Installation failed' }
$models = Join-Path $EnvDir 'models'
New-Item -ItemType Directory -Force -Path $models | Out-Null

function Get-Me332Model([string]$Url, [string]$Path, [string]$Hash) {
    if (-not (Test-Path -LiteralPath $Path) -or (Get-FileHash -LiteralPath $Path).Hash -ne $Hash) {
        curl.exe -fsSL --retry 3 -o "$Path.partial" $Url
        if ($LASTEXITCODE -or (Get-FileHash -LiteralPath "$Path.partial").Hash -ne $Hash) {
            throw "Download or integrity check failed for $Url"
        }
        Move-Item -LiteralPath "$Path.partial" -Destination $Path -Force
    }
}
Get-Me332Model 'https://storage.googleapis.com/mediapipe-models/hand_landmarker/hand_landmarker/float16/1/hand_landmarker.task' "$models\hand_landmarker.task" 'FBC2A30080C3C557093B5DDFC334698132EB341044CCEE322CCF8BCF3607CDE1'
Get-Me332Model 'https://alphacephei.com/vosk/models/vosk-model-small-cn-0.22.zip' "$EnvDir\voice.zip" '3AF8B0E7E0F835AE9D414CE5DF580237A3CFB08D586C9FBBB0F7FF29AD5B14BA'
Expand-Archive -LiteralPath "$EnvDir\voice.zip" -DestinationPath $models -Force
Write-Output "Models ready in $models"
