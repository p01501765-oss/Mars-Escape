$ErrorActionPreference='Stop'
Set-Location $PSScriptRoot
$python='..\.voice-env\Scripts\python.exe'
& $python -m PyInstaller --noconfirm --clean --windowed --onedir --name VoiceDesk --collect-all vosk --collect-data pypinyin --hidden-import _cffi_backend --distpath ..\delivery --workpath ..\.voice-env\freeze --specpath ..\.voice-env app.py *> ..\.voice-env\build.log
if ($LASTEXITCODE){Get-Content ..\.voice-env\build.log -Tail 20; throw 'Build failed'}
$dest='..\delivery\VoiceDesk'
foreach($p in 'models','sim','samples','vocab.json','policy.npz','speak.ps1','cases.tsv'){
    Copy-Item -LiteralPath $p -Destination $dest -Recurse -Force
}
$test=Start-Process -FilePath "$dest\VoiceDesk.exe" -ArgumentList '--self-test' -PassThru -WindowStyle Hidden
if(-not $test.WaitForExit(55000)){throw 'Self-test timeout'}
Get-Content "$dest\check.txt" -Encoding utf8
