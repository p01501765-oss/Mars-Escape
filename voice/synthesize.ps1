param([string]$List = 'cases.tsv', [string]$Output = 'samples', [int]$Rate=0)
$ErrorActionPreference='Stop'
Add-Type -AssemblyName System.Speech
$dir=Join-Path $PSScriptRoot $Output
New-Item -ItemType Directory -Force -Path $dir | Out-Null
$tts=New-Object System.Speech.Synthesis.SpeechSynthesizer
try {
    $tts.SelectVoice('Microsoft Huihui Desktop')
    $tts.Rate=$Rate
    $format=New-Object System.Speech.AudioFormat.SpeechAudioFormatInfo(16000,[System.Speech.AudioFormat.AudioBitsPerSample]::Sixteen,[System.Speech.AudioFormat.AudioChannel]::Mono)
    $i=0
    foreach ($line in Get-Content (Join-Path $PSScriptRoot $List) -Encoding utf8) {
        $text=($line -split "`t")[1]
        $tts.SetOutputToWaveFile((Join-Path $dir "$i.wav"),$format)
        $tts.Speak($text)
        $tts.SetOutputToNull()
        $i++
    }
} finally { $tts.Dispose() }
