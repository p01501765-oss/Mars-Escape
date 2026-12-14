param([string]$Archive = '')
$ErrorActionPreference='Stop'
Set-Location $PSScriptRoot
$python='..\.voice-env\Scripts\python.exe'
if (-not (Test-Path $python)) {
    python -m venv ..\.voice-env
    if ($LASTEXITCODE) { throw 'Cannot create Python environment' }
}
& $python -m pip install -r requirements.txt
if ($LASTEXITCODE) { throw 'Dependency installation failed' }
if (-not $Archive) {
    $Archive='..\.voice-env\cn.zip'
    if (-not (Test-Path $Archive)) {
        curl.exe -fsSL --retry 3 https://alphacephei.com/vosk/models/vosk-model-small-cn-0.22.zip -o "$Archive.partial"
        if ($LASTEXITCODE) { throw 'Model download failed' }
        Move-Item -LiteralPath "$Archive.partial" -Destination $Archive
    }
}
if ((Get-FileHash -LiteralPath $Archive -Algorithm SHA256).Hash -ne '3AF8B0E7E0F835AE9D414CE5DF580237A3CFB08D586C9FBBB0F7FF29AD5B14BA') {
    throw 'Invalid model SHA256. Supply a verified zip using -Archive.'
}
Expand-Archive -LiteralPath $Archive -DestinationPath models -Force
& $python app.py --self-test
if ($LASTEXITCODE -or (Get-Content check.txt -Raw -Encoding utf8) -notmatch '^PASS') {throw 'Voice self-test failed'}
Write-Output 'Voice self-test passed'
