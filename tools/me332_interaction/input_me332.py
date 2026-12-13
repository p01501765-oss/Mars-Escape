"""Windows offline input for the ME332 simulator. Dry run unless --execute."""
import argparse
import json
from pathlib import Path
import queue
import subprocess
import time
import wave

from intent import Motion, understand


def transcribe(model, path):
    from vosk import KaldiRecognizer
    with wave.open(str(path), 'rb') as wav:
        if wav.getnchannels() != 1 or wav.getsampwidth() != 2 or wav.getframerate() != 16000:
            raise ValueError('Use mono, 16 kHz, 16-bit PCM WAV')
        recognizer = KaldiRecognizer(model, 16000)
        parts = []
        while data := wav.readframes(4000):
            if recognizer.AcceptWaveform(data):
                parts.append(json.loads(recognizer.Result())['text'])
        parts.append(json.loads(recognizer.FinalResult())['text'])
    return ''.join(parts).replace(' ', '')


def microphone(model):
    import sounddevice as sd
    from vosk import KaldiRecognizer
    audio = queue.Queue()
    def receive(data, frames, timing, status):
        audio.put(bytes(data))
    with sd.RawInputStream(samplerate=16000, blocksize=4000, channels=1,
                           dtype='int16', callback=receive):
        recognizer = KaldiRecognizer(model, 16000)
        print('请说出这次任务，停顿后结束。', flush=True)
        until = time.monotonic() + 16
        while time.monotonic() < until:
            if recognizer.AcceptWaveform(audio.get(timeout=3)):
                text = json.loads(recognizer.Result())['text']
                if text:
                    return text.replace(' ', '')
        return json.loads(recognizer.FinalResult())['text'].replace(' ', '')


def gestures(path):
    import cv2
    import mediapipe as mp
    vis = mp.tasks.vision
    options = vis.HandLandmarkerOptions(
        base_options=mp.tasks.BaseOptions(model_asset_path=str(path)),
        running_mode=vis.RunningMode.VIDEO, num_hands=1)
    camera = cv2.VideoCapture(0)
    motion = Motion()
    try:
        if not camera.isOpened():
            raise RuntimeError('Camera unavailable')
        with vis.HandLandmarker.create_from_options(options) as detector:
            stamp = 0
            while True:
                ok, frame = camera.read()
                if not ok:
                    raise RuntimeError('Camera read failed')
                frame = cv2.flip(frame, 1)
                image = mp.Image(image_format=mp.ImageFormat.SRGB,
                                 data=cv2.cvtColor(frame, cv2.COLOR_BGR2RGB))
                now = time.monotonic()
                stamp = max(stamp+1, int(now*1000))
                result = detector.detect_for_video(image, stamp)
                hand = result.hand_landmarks[0] if result.hand_landmarks else []
                for p in hand:
                    cv2.circle(frame, (int(p.x*frame.shape[1]), int(p.y*frame.shape[0])),
                               4, (45, 210, 240), -1)
                action = motion.update(now, hand)
                cv2.imshow('ME332 - ESC to exit', frame)
                if cv2.waitKey(1) == 27:
                    break
                if action:
                    yield action
    finally:
        camera.release()
        cv2.destroyAllWindows()


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    group = parser.add_mutually_exclusive_group(required=True)
    group.add_argument('--text')
    group.add_argument('--wav', type=Path, nargs='+')
    group.add_argument('--mic', action='store_true')
    group.add_argument('--camera', action='store_true')
    parser.add_argument('--models', type=Path, default=Path(__file__).parent / 'models')
    parser.add_argument('--execute', action='store_true', help='Send to local WSL Gazebo only')
    parser.add_argument('--partition')
    parser.add_argument('--domain', type=int, default=0)
    args = parser.parse_args()
    if args.execute and (not args.partition or not args.partition.startswith('mars_escape_')
                         or not 0 <= args.domain <= 232):
        parser.error('Supply the local Gazebo --partition and ROS --domain')
    if args.execute and args.wav and len(args.wav) > 1:
        parser.error('Use one recording per execution')

    def dispatch(action):
        print('识别结果', action or '不执行', flush=True)
        if action and args.execute:
            # Pass user settings as positional arguments, never shell source.
            subprocess.run(['wsl.exe', '-d', 'Ubuntu-22.04', '--exec', 'bash', '-c',
                'set -e; cd ~/Mars-Escape; source /opt/ros/humble/setup.bash; '
                'source ~/gz_ros2_control_ws/install/setup.bash; source install/setup.bash; '
                'export GZ_PARTITION="$1" ROS_DOMAIN_ID="$2" ROS_LOCALHOST_ONLY=1 GZ_VERSION=harmonic; '
                'export GZ_IP=$(hostname -I | cut -d " " -f1); '
                'ros2 run mars_robot_description me332_action.py "$3"',
                'me332', args.partition, str(args.domain), action], check=True)

    if args.camera:
        for action in gestures(args.models / 'hand_landmarker.task'):
            dispatch(action)
    elif args.text:
        dispatch(understand(args.text))
    else:
        import vosk
        vosk.SetLogLevel(-1)
        model = vosk.Model(str(args.models / 'vosk-model-small-cn-0.22'))
        for path in args.wav or [None]:
            text = transcribe(model, path) if path else microphone(model)
            print(path or '麦克风', text, flush=True)
            dispatch(understand(text))


if __name__ == '__main__':
    main()
