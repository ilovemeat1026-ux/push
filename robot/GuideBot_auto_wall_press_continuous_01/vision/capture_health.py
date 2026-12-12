"""Verify content changes, independently of driver frame counters."""
import hashlib
class CaptureHealth:
    def __init__(self,timeout=1.):self.digest=None;self.changed_at=None;self.repeats=0;self.timeout=timeout
    def accept(self,data,now):
        digest=hashlib.sha256(data).digest()
        if digest!=self.digest:
            self.digest=digest;self.changed_at=now;self.repeats=0;return True
        self.repeats+=1
        if now-self.changed_at>=self.timeout and self.repeats>=3:
            raise RuntimeError('camera_rgb_content_frozen: counters are not evidence of new image content')
        return False
