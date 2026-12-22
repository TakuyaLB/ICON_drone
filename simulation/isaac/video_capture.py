"""Record only the Isaac viewport via Replicator and ffmpeg."""
import subprocess
from pathlib import Path

class ViewportRecorder:
    def __init__(self, path):
        import omni.replicator.core as rep
        from omni.kit.viewport.utility import get_active_viewport
        self.viewport=get_active_viewport()
        if self.viewport is None: raise RuntimeError('No viewport available for recording')
        self.viewport.resolution=(640,360)
        self.annotator=rep.AnnotatorRegistry.get_annotator('rgb')
        self.annotator.attach([self.viewport.render_product_path])
        self.path=Path(path);self.path.parent.mkdir(parents=True,exist_ok=True)
        self.encoder=subprocess.Popen(['ffmpeg','-hide_banner','-loglevel','error','-y','-f','rawvideo','-vcodec','rawvideo','-pix_fmt','rgb24','-s','640x360','-r','12.5','-i','-','-an','-c:v','libx264','-pix_fmt','yuv420p','-movflags','+faststart',str(self.path)],stdin=subprocess.PIPE)
        self.frames=0
    def capture(self):
        import numpy as np
        frame=np.asarray(self.annotator.get_data())
        if frame.shape[:2] != (360,640) or frame.ndim!=3: return
        self.encoder.stdin.write(np.ascontiguousarray(frame[:,:,:3],dtype=np.uint8).tobytes());self.frames+=1
    def close(self):
        self.annotator.detach([self.viewport.render_product_path]);self.encoder.stdin.close();code=self.encoder.wait(timeout=30)
        if code or not self.frames: raise RuntimeError(f'Video encoder failed ({code}); frames={self.frames}')
