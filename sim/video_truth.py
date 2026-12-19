"""Overhead-video ground truth for the sim_check_real.py moves (Dec 18 clips IMG_7498-7513).

Per frame (4 fps): find the floor ArUco tag (DICT_4X4_50 id 0, 150 mm), warp the floor to a metric
top view, segment the dark robot, take the centre of its thick core (the body), and lift that point
onto the plane z = HB (body top, 80 mm) with the camera pose from solvePnP (iPhone focal length
assumed ~1500 px at 1920 px). Heading change comes from the 6-fold phase of the leg pixels,
unwrapped frame to frame. When the robot covers the tag, the frame is matched to a reference frame
of the same carpet with ORB + RANSAC (pass the reference video and time).

    python -m sim.video_truth IMG_7498.MOV out.json [ref.MOV ref_t]
"""
import cv2, numpy as np, sys, json, subprocess, os
D=cv2.aruco.getPredefinedDictionary(cv2.aruco.DICT_4X4_50)
P=cv2.aruco.DetectorParameters(); P.cornerRefinementMethod=cv2.aruco.CORNER_REFINE_SUBPIX
det=cv2.aruco.ArucoDetector(D,P)
S=150.0; MPP=2.5; R=1000; THR=85; HB=float(os.environ.get('HB','80'))
REF={}
orb=cv2.ORB_create(6000); bf=cv2.BFMatcher(cv2.NORM_HAMMING)
OBJ=np.float32([[-S/2,S/2,0],[S/2,S/2,0],[S/2,-S/2,0],[-S/2,-S/2,0]])
def frames(path,fps=4):
    w,h=[int(x) for x in subprocess.check_output(['ffprobe','-v','error','-select_streams','v:0','-show_entries','stream=width,height:stream_side_data=rotation','-of','csv=p=0',path]).decode().split()[0].split(',')[:2]]
    p=subprocess.Popen(['ffmpeg','-v','error','-i',path,'-vf',f'fps={fps}','-f','rawvideo','-pix_fmt','bgr24','-'],stdout=subprocess.PIPE)
    # autorotate may swap dims: probe one frame size
    probe=subprocess.check_output(['ffmpeg','-v','error','-i',path,'-frames:v','1','-f','rawvideo','-pix_fmt','bgr24','-'])
    if len(probe)!=w*h*3: raise SystemExit('size')
    if True:
        # detect rotation by decoding a png
        pass
    k=0
    while True:
        b=p.stdout.read(w*h*3)
        if len(b)<w*h*3: break
        yield k/fps, np.frombuffer(b,np.uint8).reshape(h,w,3); k+=1
def dims(path):
    probe=subprocess.check_output(['ffmpeg','-v','error','-i',path,'-frames:v','1','-f','image2pipe','-vcodec','png','-'])
    im=cv2.imdecode(np.frombuffer(probe,np.uint8),1); return im.shape[1],im.shape[0]
def measure(img):
    g=cv2.cvtColor(img,cv2.COLOR_BGR2GRAY)
    h_,w_=g.shape; f=1500.0*max(w_,h_)/1920
    K=np.array([[f,0,w_/2],[0,f,h_/2],[0,0,1]])
    c,ids,_=det.detectMarkers(g)
    px=(OBJ[:,:2]*[1,-1]+R)/MPP
    H=None
    if ids is not None and 0 in np.array(ids).ravel():
        j=list(np.array(ids).ravel()).index(0); c=c[j][0].astype(np.float32)
        ok,rv,tv=cv2.solvePnP(OBJ,c,K,None,flags=cv2.SOLVEPNP_IPPE_SQUARE)
        H=cv2.getPerspectiveTransform(c,px.astype(np.float32))
    elif REF:
        kp,des=orb.detectAndCompute(g,(g>70).astype(np.uint8)*255)
        if des is None: return None
        ms=bf.knnMatch(des,REF['des'],k=2); good=[m for m,n2 in (x for x in ms if len(x)==2) if m.distance<0.75*n2.distance]
        if len(good)<40: return None
        A=np.float32([kp[m.queryIdx].pt for m in good]); B=np.float32([REF['kp'][m.trainIdx].pt for m in good])
        Hr,inl=cv2.findHomography(A,B,cv2.RANSAC,4.0)
        if Hr is None or inl.sum()<30: return None
        H=REF['H']@Hr
        # pose from floor homography: image->floor(mm)
        Mpx=np.array([[MPP,0,-R],[0,-MPP,R],[0,0,1]])@H
        G=np.linalg.inv(K)@np.linalg.inv(Mpx); G/=np.linalg.norm(G[:,0]); 
        if G[2,2]<0: G=-G
        r1,r2,t=G[:,0],G[:,1],G[:,2]; r2=r2/np.linalg.norm(r2); r3=np.cross(r1,r2)
        Rm=np.stack([r1,np.cross(r3,r1),r3],1); rv=cv2.Rodrigues(Rm)[0]; tv=t.reshape(3,1)
    if H is None: return None
    n=int(2*R/MPP); wimg=cv2.warpPerspective(img,H,(n,n),borderValue=(255,255,255))
    valid=cv2.warpPerspective(np.full(g.shape,255,np.uint8),H,(n,n))
    hsv=cv2.cvtColor(wimg,cv2.COLOR_BGR2HSV)
    m=(hsv[...,2]<THR).astype(np.uint8); cc=n//2; hh=int(110/MPP); m[cc-hh:cc+hh,cc-hh:cc+hh]=0
    m=cv2.morphologyEx(m,cv2.MORPH_CLOSE,np.ones((9,9),np.uint8)); m=cv2.morphologyEx(m,cv2.MORPH_OPEN,np.ones((5,5),np.uint8))
    k,lab,st,cen=cv2.connectedComponentsWithStats(m)
    if k<2: return None
    i=1+np.argmax(st[1:,4])
    mm=np.isin(lab,[j for j in range(1,k) if st[j,4]>800]).astype(np.uint8)
    # fill holes
    ff=mm.copy()*255; fl=np.zeros((n+2,n+2),np.uint8); cv2.floodFill(ff,fl,(0,0),128); mm=((ff!=128)).astype(np.uint8)
    # touches image border?
    edge=cv2.dilate((valid<128).astype(np.uint8),np.ones((7,7),np.uint8))
    touch=int((edge&mm).sum())
    return dict(mm=mm,H=H,rv=rv,tv=tv,K=K,touch=touch)
def locate(fr,prior,rad=120):
    mm,H,rv,tv,K=fr['mm'],fr['H'],fr['rv'],fr['tv'],fr['K']; n=mm.shape[0]
    dt=cv2.distanceTransform(mm,cv2.DIST_L2,5)
    yy,xx=np.mgrid[0:n,0:n]
    if prior is not None:
        px,py=(prior[0]+R)/MPP,(R-prior[1])/MPP
        win=(xx-px)**2+(yy-py)**2<(rad/MPP)**2
        dtw=dt*win
    else: dtw=dt*((dt*MPP)<110)
    if dtw.max()*MPP<40: return None
    core=dtw>0.6*dtw.max(); ys,xs=np.nonzero(core); cx,cy=xs.mean(),ys.mean()
    X0,Y0=cx*MPP-R, R-cy*MPP   # floor-plane mm
    # leg 6-fold phase from pixels at 110-260 mm radius
    ys,xs=np.nonzero(mm); X=xs*MPP-R-X0; Y=R-ys*MPP-Y0; r=np.hypot(X,Y); s=(r>110)&(r<260)
    ph=np.angle(np.sum(np.exp(6j*np.arctan2(Y[s],X[s]))))/6; amp=abs(np.mean(np.exp(6j*np.arctan2(Y[s],X[s]))))
    # body point: image pixel of floor point, then ray to plane z=HB
    Hi=np.linalg.inv(H); p=Hi@np.array([cx,cy,1]); u,v=p[0]/p[2],p[1]/p[2]
    Rm,_=cv2.Rodrigues(rv); d=Rm.T@np.linalg.inv(K)@np.array([u,v,1]); o=-Rm.T@tv.ravel()
    t=(HB-o[2])/d[2]; Xb,Yb=(o+t*d)[:2]
    return dict(X=float(Xb),Y=float(Yb),X0=float(X0),Y0=float(Y0),ph=float(np.degrees(ph)),amp=float(amp),camh=float(o[2]),dtmax=float(dtw.max()*MPP),touch=fr['touch'])
if __name__=='__main__':
    path=sys.argv[1]; w,h=dims(path); frs=[]
    if len(sys.argv)>3:
        rp,rt=sys.argv[3],sys.argv[4]
        b=subprocess.check_output(['ffmpeg','-v','error','-ss',rt,'-i',rp,'-frames:v','1','-f','image2pipe','-vcodec','png','-'])
        im=cv2.imdecode(np.frombuffer(b,np.uint8),1); g=cv2.cvtColor(im,cv2.COLOR_BGR2GRAY)
        c,ids,_=det.detectMarkers(g); j=list(np.array(ids).ravel()).index(0); c=c[j][0].astype(np.float32)
        REF['H']=cv2.getPerspectiveTransform(c,((OBJ[:,:2]*[1,-1]+R)/MPP).astype(np.float32))
        REF['kp'],REF['des']=orb.detectAndCompute(g,(g>70).astype(np.uint8)*255)
    p=subprocess.Popen(['ffmpeg','-v','error','-i',path,'-vf','fps=4','-f','rawvideo','-pix_fmt','bgr24','-'],stdout=subprocess.PIPE)
    k=0
    while True:
        b=p.stdout.read(w*h*3)
        if len(b)<w*h*3: break
        r=measure(np.frombuffer(b,np.uint8).reshape(h,w,3))
        if r: r['t']=k/4; frs.append(r)
        k+=1
    out=[]; prior=None
    for fr in reversed(frs):
        r=locate(fr,prior)
        if r is None: continue
        if prior is not None and np.hypot(r['X0']-prior[0],r['Y0']-prior[1])>100: continue
        prior=(r['X0'],r['Y0']); r['t']=fr['t']; out.append(r)
    out=out[::-1]
    json.dump(out,open(sys.argv[2],'w'))
    print(path,len(out),k)
