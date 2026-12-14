param([string]$Voice='Yaoyao',[string]$Set='blind')
$ErrorActionPreference='Stop'
Add-Type -AssemblyName System.Runtime.WindowsRuntime
$null=[Windows.Media.SpeechSynthesis.SpeechSynthesizer,Windows.Media.SpeechSynthesis,ContentType=WindowsRuntime]
$null=[Windows.Media.SpeechSynthesis.SpeechSynthesisStream,Windows.Media.SpeechSynthesis,ContentType=WindowsRuntime]
$synth=[Windows.Media.SpeechSynthesis.SpeechSynthesizer]::new()
$synth.Voice=[Windows.Media.SpeechSynthesis.SpeechSynthesizer]::AllVoices | Where-Object DisplayName -eq "Microsoft $Voice"
$wait=([System.WindowsRuntimeSystemExtensions].GetMethods() | Where-Object {$_.Name -eq 'AsTask' -and $_.IsGenericMethod -and $_.GetParameters().Count -eq 1 -and $_.GetGenericArguments().Count -eq 1} | Select-Object -First 1).MakeGenericMethod([Windows.Media.SpeechSynthesis.SpeechSynthesisStream])
$dir=Join-Path $PSScriptRoot "$Voice-raw"
New-Item -ItemType Directory -Force -Path $dir | Out-Null
$i=0
foreach($line in Get-Content (Join-Path $PSScriptRoot "$Set.tsv") -Encoding utf8){
    $op=$synth.SynthesizeTextToStreamAsync(($line -split "`t")[1])
    $stream=$wait.Invoke($null,@($op)).GetAwaiter().GetResult()
    $src=[System.IO.WindowsRuntimeStreamExtensions]::AsStreamForRead($stream)
    $target=[IO.File]::Create((Join-Path $dir "$i.wav"))
    try {$src.CopyTo($target)} finally {$target.Dispose();$src.Dispose();$stream.Dispose()}
    $i++
}
$synth.Dispose()
