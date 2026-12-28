from review_batch import OUT,REPORT,TARGET,cv2,np
from collections import Counter
import json
KEYS='52423 54f1e 5a808 5c4f7 62ac4 a19a9 c5752'.split()

def detect(im):
    gray=cv2.cvtColor(im,cv2.COLOR_BGR2GRAY)
    b,g,r=cv2.split(im)
    red=cv2.subtract(r,cv2.max(b,g))
    boxes=[]
    for level in [94,75,115,60,133]:
        mask=cv2.threshold(gray,level,255,cv2.THRESH_BINARY_INV)[1]
        for c in cv2.findContours(mask,cv2.RETR_EXTERNAL,cv2.CHAIN_APPROX_SIMPLE)[0]:
            x,y,w,h=cv2.boundingRect(c)
            if min(w,h)<15 or max(w,h)>145 or not .53<w/h<1.9:continue
            if not .52<cv2.contourArea(c)/(w*h)<.88:continue
            if any(abs(x+w/2-a-u/2)<.45*max(w,u) and abs(y+h/2-b-v/2)<.45*max(h,v) for _,a,b,u,v in boxes):continue
            roi=np.s_[y+h//8:y+h-h//8,x+w//8:x+w-w//8]
            if np.mean(gray[roi]<90)<.21:continue
            rc=np.mean(red[roi]>21)
            wc=np.mean(g[roi]>122)
            if rc<.04 and wc<.06:continue
            boxes.append([int(rc<.04),x,y,w,h])
    return boxes
if __name__=='__main__':
 for k in KEYS:
    paths=sorted((OUT/'images').glob(k+'*.jpg'))
    data=[detect(cv2.imread(str(p))[140:500]) for p in paths]
    print(k,len(data),Counter((sum(not b[0] for b in a),sum(b[0] for b in a)) for a in data).most_common(6),flush=True)
    (REPORT/(k+'.json')).write_text(json.dumps(data))
