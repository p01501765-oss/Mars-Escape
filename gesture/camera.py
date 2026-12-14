"""Live single-hand control. By default only preview, with no ROS process."""
import argparse
import csv
import time
import cv2
import mediapipe as mp
from motion import ROOT, LABELS, recognize, measure
from simulation import Simulation


def run(args):
    vision=mp.tasks.vision
    options=vision.HandLandmarkerOptions(
        base_options=mp.tasks.BaseOptions(model_asset_buffer=(ROOT/'hand.task').read_bytes()),
        running_mode=vision.RunningMode.VIDEO,num_hands=2)
    camera=cv2.VideoCapture(args.camera, cv2.CAP_DSHOW)
    sim=None
    title='ME332 | ESC quits | SPACE cancels clip'
    try:
        if not camera.isOpened():
            raise RuntimeError('Camera unavailable')
        with vision.HandLandmarker.create_from_options(options) as detector:
            if args.execute:
                sim=Simulation(args.color,not args.headless)
            stamp=0
            state='Remove hand'
            last=time.monotonic()
            result=''
            samples=[]
            trials=LABELS[1:]*3 if args.evaluate else []
            scores=[]
            while True:
                ok,frame=camera.read()
                if not ok:
                    raise RuntimeError('Camera read failed')
                frame=cv2.flip(frame,1)
                h,w=frame.shape[:2]
                image=mp.Image(image_format=mp.ImageFormat.SRGB,
                               data=cv2.cvtColor(frame,cv2.COLOR_BGR2RGB))
                now=time.monotonic()
                stamp=max(stamp+1,int(now*1000))
                hands=detector.detect_for_video(image,stamp).hand_landmarks
                allowed=sim.allowed if sim else LABELS[1:]
                if args.evaluate and not trials:
                    allowed=[]
                if not allowed or len(hands)>1:
                    state='Remove hand'
                    last=now
                elif not hands:
                    if now-last>.2:
                        state='Remove hand'
                    if now-last>.30:
                        state='Show one hand'
                else:
                    last=now
                    hand=hands[0]
                    x,y,o=measure(hand,w,h)
                    for p in hand:
                        cv2.circle(frame,(int(p.x*w),int(p.y*h)),3,(100,230,240),-1)
                    cv2.circle(frame,(int(x*w),int((1-y)*h)),9,(100,255,90),2)
                    if state=='Show one hand':
                        state='Hold start pose'
                        start=now
                        samples=[]
                        result=''
                    elif state=='Hold start pose' and now-start>=.25:
                        state='MOVE'
                        start=now
                    if state=='MOVE':
                        samples.append([now,x,y,o])
                        cv2.rectangle(frame,(0,h-10),(int(w*min(1,(now-start)/1.20)),h),(70,255,120),-1)
                        decision=recognize(samples)
                        if decision:
                            action,score=decision
                            accepted=action in allowed
                            result=f'{action} {score:.2f} '+('OK' if accepted else 'ignored')
                            print(result,flush=True)
                            if trials:
                                scores.append((trials.pop(0),action,round(score,4)))
                                if not trials:
                                    path=ROOT/time.strftime('evaluation_%Y%m%d_%H%M%S.csv')
                                    with path.open('w',newline='') as file:
                                        writer=csv.writer(file)
                                        writer.writerow(['requested','predicted','confidence'])
                                        writer.writerows(scores)
                                    result=f'{sum(a==b for a,b,_ in scores)} / {len(scores)} correct'
                                    print(path,result)
                            if sim and accepted:
                                sim.send(action)
                            state='Remove hand'
                status=sim.status if sim else 'PREVIEW ONLY'
                if args.evaluate:
                    status=f'Trial {len(scores)+1}/30: {trials[0]}' if trials else 'Finished - ESC'
                for i,line in enumerate([status,state,result]):
                    scale=min(.62,(w-25)/max(1,cv2.getTextSize(line,0,1,2)[0][0]))
                    cv2.putText(frame,line,(10,23+i*28),0,scale,(0,0,0),4,cv2.LINE_AA)
                    cv2.putText(frame,line,(10,23+i*28),0,scale,(90,250,155),1,cv2.LINE_AA)
                cv2.imshow(title,frame)
                key=cv2.waitKey(1)
                if key==27 or cv2.getWindowProperty(title,cv2.WND_PROP_VISIBLE)<1:
                    break
                if key==32:
                    state='Remove hand'
                    last=now
                if args.check and stamp and now-begin>4:
                    break
    finally:
        camera.release()
        cv2.destroyAllWindows()
        if sim:
            sim.close()


if __name__=='__main__':
    parser=argparse.ArgumentParser()
    mode=parser.add_mutually_exclusive_group()
    mode.add_argument('--execute',action='store_true')
    mode.add_argument('--evaluate',action='store_true')
    parser.add_argument('--headless',action='store_true')
    mode.add_argument('--check',action='store_true')
    parser.add_argument('--color',choices=['red','green','blue'],default='blue')
    parser.add_argument('--camera',type=int,default=0)
    begin=time.monotonic()
    run(parser.parse_args())
