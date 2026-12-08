
from __future__ import annotations
import argparse
import hashlib
import json
from pathlib import Path
import struct
import sys
import threading
import time
import zlib

import numpy as np
from PIL import Image, ImageOps

from sobel_reference import sobel

STATUSES = {0:'ok', 1:'length', 2:'payload_crc', 3:'header_crc', 4:'timeout', 5:'sobel_shape'}


def crc(data: bytes) -> int:
    return zlib.crc32(data) & 0xffffffff


def frame_header(frame_id: int, length: int, payload_crc: int) -> bytes:
    prefix = struct.pack('<4sIII', b'NXC1', frame_id, length, payload_crc)
    return prefix + struct.pack('<I', crc(prefix))


def encode_frame(frame_id: int, gray: np.ndarray) -> bytes:
    if gray.shape != (128,128) or gray.dtype != np.uint8:
        raise ValueError('Exactly 128x128 uint8 grayscale pixels required')
    payload = gray.tobytes(order='C')
    return frame_header(frame_id, len(payload), crc(payload)) + payload


def decode_header(data: bytes) -> dict:
    if len(data) != 40 or data[:4] != b'NXE1':
        raise ValueError('Wrong native camera response header')
    if crc(data[:36]) != struct.unpack_from('<I', data,36)[0]:
        raise ValueError('Response header CRC mismatch')
    fields = struct.unpack('<4s9I',data)[1:]
    result = dict(zip(('frame_id','status','pixels','edges','edge_crc','packed_length',
                       'packed_crc','processing_cycles','header_crc'),fields))
    if result['status'] not in STATUSES:
        raise ValueError('Unknown response status')
    if result['packed_length'] != (2048 if result['status']==0 else 0):
        raise ValueError('Invalid response payload length')
    return result


def unpack_edges(header: dict, packed: bytes) -> np.ndarray:
    if header['status'] != 0 or len(packed)!=2048 or crc(packed)!=header['packed_crc']:
        raise ValueError('Missing or corrupt edge bitmap')
    edges = np.unpackbits(np.frombuffer(packed,np.uint8), bitorder='little').reshape(128,128)
    if header['pixels']!=16384 or int(edges.sum())!=header['edges'] or crc(edges.tobytes())!=header['edge_crc']:
        raise ValueError('Edge count/unpacked CRC mismatch')
    return edges


def read_exact(port, length: int, timeout: float=5) -> bytes:
    limit=time.monotonic()+timeout;data=bytearray()
    while len(data)<length and time.monotonic()<limit:
        block=port.read(length-len(data))
        if block:data.extend(block)
    if len(data)!=length:raise TimeoutError(f'UART response incomplete: {len(data)}/{length}')
    return bytes(data)


def exchange(port, packet: bytes) -> tuple[dict,bytes,float]:
    begin=time.monotonic();n=port.write(packet)
    if n!=len(packet):raise IOError('Incomplete serial write')
    port.flush()
    header=decode_header(read_exact(port,40))
    packed=read_exact(port,header['packed_length'])
    return header,packed,time.monotonic()-begin


def close_transport(port, record: dict):
    
    try:
        if port.is_open:
            port.write(b'M');port.flush()
    except Exception as error:
        record['transport_mute_error']=repr(error)
    finally:
        try:port.close()
        except Exception as error:record['transport_close_error']=repr(error)


def prepare_gray(bgr: np.ndarray) -> np.ndarray:
    
    rgb=Image.fromarray(bgr[:,:,::-1].copy())
    resized=ImageOps.contain(rgb.convert('L'),(128,128),Image.Resampling.LANCZOS)
    canvas=Image.new('L',(128,128),0)
    canvas.paste(resized,((128-resized.width)//2,(128-resized.height)//2))
    return np.asarray(canvas,dtype=np.uint8).copy()


class LatestCamera:
    
    def __init__(self,index:int,width:int,height:int,fps:float):
        self.index=index;self.width=width;self.height=height;self.fps=fps
        self.condition=threading.Condition();self.stop=threading.Event()
        self.latest=None;self.error=None;self.count=0;self.backend=None
        self.thread=threading.Thread(target=self._run,name='native-camera-capture',daemon=True)

    def _run(self):
        cap=None
        try:
            import cv2
            if sys.platform == 'darwin':
                api = cv2.CAP_AVFOUNDATION
                hint = ('Allow the launching app in System Settings > Privacy & Security > Camera, '
                        'close other camera apps, and check the camera index.')
            else:
                api = cv2.CAP_DSHOW if sys.platform == 'win32' else cv2.CAP_ANY
                hint = 'Close other camera apps and check the camera index.'
            cap = cv2.VideoCapture(self.index, api)
            if not cap.isOpened():
                raise RuntimeError(f'Camera unavailable. {hint}')
            if sys.platform != 'darwin':
                cap.set(cv2.CAP_PROP_FRAME_WIDTH, self.width)
                cap.set(cv2.CAP_PROP_FRAME_HEIGHT, self.height)
                cap.set(cv2.CAP_PROP_FPS, self.fps)
            self.backend = cap.getBackendName()
            while not self.stop.is_set():
                ok,bgr=cap.read()
                if not ok or bgr is None:raise RuntimeError('Camera frame capture failed')
                with self.condition:
                    self.count+=1;self.latest=(self.count,time.monotonic(),bgr)
                    self.condition.notify_all()
        except BaseException as e:
            with self.condition:self.error=e;self.condition.notify_all()
        finally:
            if cap is not None:cap.release()

    def __enter__(self):
        self.thread.start()
        try:
            self.receive(-1,timeout=10)
            time.sleep(.8)
            return self
        except BaseException:
            self.stop.set();self.thread.join(timeout=4)
            raise

    def receive(self,after:int,timeout:float=10):
        deadline=time.monotonic()+timeout
        with self.condition:
            while self.latest is None or self.latest[0]<=after:
                if self.error is not None:raise RuntimeError('Camera source failed') from self.error
                remain=deadline-time.monotonic()
                if remain<=0:raise TimeoutError('No fresh camera frame')
                self.condition.wait(min(remain,.5))
            if self.error is not None:raise RuntimeError('Camera source failed') from self.error
            seq,stamp,bgr=self.latest
            return seq,stamp,bgr.copy()

    def __exit__(self,*exc):
        self.stop.set();self.thread.join(timeout=4)
        if self.thread.is_alive():raise RuntimeError('Camera capture thread did not stop')


def main():
    ap=argparse.ArgumentParser(description=__doc__)
    ap.add_argument('--port',required=True);ap.add_argument('--baud',type=int,default=921600)
    ap.add_argument('--camera-index',type=int,required=True);ap.add_argument('--frames',type=int,default=6)
    ap.add_argument('--width',type=int,default=320);ap.add_argument('--height',type=int,default=240)
    ap.add_argument('--camera-fps',type=float,default=15);ap.add_argument('--output',type=Path,required=True)
    ap.add_argument('--save-first',action='store_true',help='Save only the first input and its derived edge comparison locally')
    args=ap.parse_args()
    if not 1<=args.frames<=300 or args.baud not in (115200,921600):ap.error('Bounded frame count and supported baud required')
    args.output.mkdir(parents=True,exist_ok=False)
    import serial
    record={'schema':'native-camera-live-v1','status':'In progress','baud':args.baud,'frames':[],
            'threshold':128,'pc_preprocessing':'Pillow L grayscale, aspect-fit LANCZOS into black128x128',
            'fpga_processing':'Unchanged HDL Coder native Sobel/L1/threshold/border mask',
            'saved_camera_frames':0,'outputs':'DACs remain zero; no camera-derived XY paths'}
    def save():
        (args.output/'summary.json').write_text(json.dumps(record,indent=2)+'\n')
    port=serial.Serial(port=None,baudrate=args.baud,timeout=.1,write_timeout=4)
    port.dtr=False;port.rts=False;port.port=args.port
    try:
        port.open()
        
        hello,_,_=exchange(port,frame_header(0,0,0))
        if hello['frame_id']!=0 or hello['status']!=1:raise RuntimeError('Native camera firmware handshake failed')
        record['handshake']=hello;save()
        with LatestCamera(args.camera_index,args.width,args.height,args.camera_fps) as camera:
            previous=-1;begin=time.monotonic()
            for i in range(args.frames):
                seq,stamp,bgr=camera.receive(previous);previous=seq
                gray=prepare_gray(bgr);packet=encode_frame(seq,gray)
                age=time.monotonic()-stamp
                header,packed,elapsed=exchange(port,packet)
                if header['frame_id']!=seq or header['status']!=0:raise RuntimeError(f'FPGA rejected frame {seq}: {header}')
                edges=unpack_edges(header,packed)
                # Verification only: this result is never sent to or used by the FPGA.
                reference=sobel(gray,128)['edge'].astype(np.uint8)
                mismatch=int(np.count_nonzero(edges!=reference))
                row={'frame_id':seq,'source_shape':list(bgr.shape),'capture_age_at_send_ms':age*1000,
                     'input_sha256':hashlib.sha256(gray.tobytes()).hexdigest(),
                     'transaction_seconds':elapsed,'input_wire_bytes':len(packet),
                     'output_wire_bytes':40+len(packed),'comparison_mismatches':mismatch,**header}
                record['frames'].append(row);save()
                if mismatch:raise RuntimeError(f'FPGA edge mismatch on frame {seq}: {mismatch}')
                if i==0 and args.save_first:
                    Image.fromarray(bgr[:,:,::-1].copy()).save(args.output/'camera_frame.png')
                    Image.fromarray(gray).save(args.output/'gray128.png')
                    Image.fromarray(edges*255).save(args.output/'fpga_edges.png')
                    Image.fromarray(reference*255).save(args.output/'reference_edges.png')
                    record['saved_camera_frames']=1
                print(f'Frame {seq}: {header["edges"]} edges, exact match, {elapsed:.3f}s round trip',flush=True)
            record['total_seconds']=time.monotonic()-begin
            record['new_frames_per_second']=args.frames/record['total_seconds']
            record['camera_captured_frames']=camera.count;record['backend']=camera.backend
        record['status']='Passed'
    except BaseException as e:
        record['status']='Failed';record['error']=repr(e);raise
    finally:
        try:close_transport(port,record)
        finally:save()
    print(json.dumps(record,indent=2))


if __name__=='__main__':main()
