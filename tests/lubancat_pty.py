"""On the LubanCat only. Run inside the existing k1_vision code directory.
Uses a private PTY, dummy camera frames and synthetic YOLO outputs. Never
touches the robot UART, the mounted camera, the NPU, or the live process.
"""
import os, pty, select, struct, subprocess, sys, tempfile, time
from pathlib import Path

child = r"""
from pathlib import Path
import os, sys, time, types
import numpy as np
import cv2, serial
import main, k1_vision
from material_yolo import MaterialYoloDetection, YOLO_CLASS_NAMES
sys.path.insert(0, str(k1_vision.RING_ALIGN_SCRIPT.parent))
import ring_align_serial as ra
tmp=Path(os.environ['XDG_RUNTIME_DIR'])
port=sys.argv[1]
assert port.startswith('/dev/pts/')
original_open=serial.Serial.open
def safe_open(self):
    assert self.port==port
    return original_open(self)
serial.Serial.open=safe_open
def no_ui(*a,**k): pass
for name in ('namedWindow','resizeWindow','setMouseCallback','imshow','destroyAllWindows'):
    setattr(cv2,name,no_ui)
cv2.waitKey=lambda ms: time.sleep(ms/1000) or -1
cv2.setNumThreads(1)
class DummyYolo:
    def __init__(self,*a,**k): pass
    def detect(self,frame):
        c=int((tmp/'color').read_text())
        return ([MaterialYoloDetection(c-1,c,YOLO_CLASS_NAMES[c-1],.99,580,300,700,420,640,360,60)],12.)
    def close(self): pass
main.MaterialYoloDetector=DummyYolo
im=np.full((720,1280,3),242,np.uint8)
cv2.line(im,(100,140),(1180,140),(10,10,10),5)
def fetch():
    time.sleep(.030)
    main.camera_last_frame_timestamp=time.monotonic()
    return im.copy()
main.read_camera=fetch
main.close_camera=no_ui
class FakeCamera:
    def __init__(self,device,*a):
        assert device=='/dev/unused'
    def set(self,*a): return True
    def isOpened(self): return True
    def read(self): return True,fetch()
    def release(self): pass
cv2.VideoCapture=FakeCamera
class SimNPU:
    def __init__(self,*a,**k): pass
    def load_rknn(self,*a): return 0
    def init_runtime(self): return 0
    def release(self): pass
api=types.ModuleType('rknnlite.api')
api.RKNNLite=SimNPU
sys.modules['rknnlite.api']=api
ra.rr.recognize=lambda *args:[dict(center_valid=True,center=(640,360),box_center=(640,360),confidence=.95)]
def run_ring(args):
    assert args.serial_device==port
    saved=sys.argv
    try:
        sys.argv=['ring_align_serial','--device','/dev/unused','--serial-device',port,'--exit-on-idle','--headless']
        assert ra.main()==0
    finally: sys.argv=saved
k1_vision._run_ring_align=run_ring
sys.argv=['check','--device','/dev/unused','--serial-device',port,'--qr-device','none']
k1_vision.listen(main.parse_args())
"""

def test():
    with tempfile.TemporaryDirectory(prefix='match-pty-') as name:
        tmp=Path(name)
        target=tmp/'color'
        target.write_text('1')
        master,slave=pty.openpty()
        log=tmp/'test.log'
        with log.open('wb') as stream:
            proc=subprocess.Popen([sys.executable,'-Bu','-c',child,os.ttyname(slave)],
                stdout=stream,stderr=subprocess.STDOUT,env=dict(os.environ,XDG_RUNTIME_DIR=name))
            def send(cmd):
                assert proc.poll() is None
                os.write(master,bytes([0xaa,cmd,0xbb]))
            def frame(code,size):
                end=time.monotonic()+6
                buf=bytearray()
                while time.monotonic()<end:
                    if proc.poll() is not None: raise RuntimeError("test worker exited")
                    if select.select([master],[],[],0.05)[0]:
                        buf.extend(os.read(master,1))
                    if len(buf)>=2 and buf[:2]!=bytes([0xcc,code]):
                        del buf[0]
                    if len(buf)>=size:
                        if buf[size-1]==0xdd: return bytes(buf)
                        del buf[0]
                raise TimeoutError(f'No frame {code}: {buf.hex()}')
            def align(cmd):
                send(cmd)
                time.sleep(.020)
                send(0x14)
                if cmd==7:
                    for _ in range(4):
                        assert struct.unpack('<BBHHB',frame(5,7))[2:4]==(640,360)
                else:
                    for _ in range(7):
                        t=struct.unpack('<BBHHfB',frame(3,11))
                        assert t[2:4]==(640,360) and abs(t[4])<=.8, t
                send(1)
                time.sleep(.28)
            def color(c,wrong=False):
                target.write_text(str(c))
                send(2)
                assert frame(2,6)==bytes([0xcc,2,0,0,c,0xdd])
                if not wrong: send(1)
                time.sleep(.1 if wrong else .22)
            try:
                until=time.monotonic()+6
                while b'Serial connected' not in log.read_bytes():
                    if proc.poll() is not None or time.monotonic()>until: raise TimeoutError('open')
                    time.sleep(.03)
                send(1)
                for batch,chosen in [(1,2),(2,3)]:
                    align(7)
                    if batch==1: color(3,wrong=True)
                    for c in [1,2,3]: color(c)
                    time.sleep(2.25)
                    align(3)
                    color(chosen)
                    color(chosen)
                    time.sleep(2.25)
                    align(3)
                    color(chosen)
                    time.sleep(2.25)
                    print('PASS | PTY batch',batch,'| center, R/Y/B, line + ring_2 x2, tray/regrab/store color',chosen, flush=True)
                send(1)
                print('PASS | 2 batches, 13 DOWN replies incl. initial wrong color, 8 center and 28 line/ring frames, private PTY')
            except BaseException:
                print(log.read_text(errors='replace')[-2400:],file=sys.stderr)
                raise
            finally:
                proc.terminate()
                proc.wait(timeout=4)
                os.close(master)
                os.close(slave)

if __name__=='__main__':
    test()
