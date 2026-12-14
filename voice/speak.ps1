$ErrorActionPreference='Stop'
[Console]::InputEncoding = [Text.UTF8Encoding]::new($false)
Add-Type -AssemblyName System.Speech
$s=New-Object System.Speech.Synthesis.SpeechSynthesizer
try {
    $s.SelectVoice('Microsoft Huihui Desktop')
    $s.Rate=2
    $s.Speak([Console]::In.ReadToEnd())
} finally { $s.Dispose() }
