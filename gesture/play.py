"""Local camera and a separate Go2 play session. No camera images leave this process."""
import argparse
import time
import cv2
import mediapipe as mp
from motion import ROOT, measure
from play_motion import Duet
from simulation import Simulation


def main(preview=False, camera_id=0):
    vision = mp.tasks.vision
    options = vision.HandLandmarkerOptions(
        base_options=mp.tasks.BaseOptions(model_asset_buffer=(ROOT/'hand.task').read_bytes()),
        running_mode=vision.RunningMode.VIDEO, num_hands=2)
    title = 'Go2 Play | ESC exits'
    camera = cv2.VideoCapture(camera_id, cv2.CAP_DSHOW)
    sim = None
    try:
        if not camera.isOpened():
            raise RuntimeError('Camera unavailable')
        with vision.HandLandmarker.create_from_options(options) as detector:
            sim = None if preview else Simulation(play=True)
            duet = Duet()
            stamp = 0
            last = ''
            while True:
                ok, frame = camera.read()
                if not ok:
                    raise RuntimeError('Camera read failed')
                if sim and sim.proc.poll() is not None:
                    raise RuntimeError('Gazebo closed. See play log.')
                frame = cv2.flip(frame,1)
                h,w = frame.shape[:2]
                now = time.monotonic()
                stamp = max(stamp+1,int(now*1000))
                image = mp.Image(image_format=mp.ImageFormat.SRGB,
                                 data=cv2.cvtColor(frame,cv2.COLOR_BGR2RGB))
                hands = detector.detect_for_video(image,stamp).hand_landmarks
                palms = [measure(hand,w,h)[:2] for hand in hands]
                for x,y in palms:
                    cv2.circle(frame,(int(x*w),int((1-y)*h)),14,(25,175,255),3)
                if sim and not sim.allowed:
                    duet.reset()
                    prompt = 'Wait for Go2...'
                else:
                    action = duet.feed(now,palms)
                    if action:
                        last = 'Last: '+action.upper()
                        print(last,flush=True)
                        if sim:
                            sim.send(action)
                    prompt = duet.prompt
                lines = [sim.status if sim else 'PREVIEW',prompt,last,
                         'Clap > wiggle    Sway > dance    Lift > spin']
                for y,text in zip([25,53,81,h-14],lines):
                    for color,size in [((12,18,26),4),((140,255,210),1)]:
                        cv2.putText(frame,text,(12,y),0,.62,color,size,cv2.LINE_AA)
                cv2.imshow(title,frame)
                if cv2.waitKey(1)==27 or cv2.getWindowProperty(title,cv2.WND_PROP_VISIBLE)<1:
                    break
    finally:
        camera.release()
        cv2.destroyAllWindows()
        if sim:
            sim.close()


if __name__=='__main__':
    parser=argparse.ArgumentParser()
    parser.add_argument('--preview',action='store_true')
    parser.add_argument('--camera',type=int,default=0)
    args=parser.parse_args()
    main(args.preview,args.camera)
