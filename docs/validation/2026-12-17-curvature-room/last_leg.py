import csv,math,sys,numpy as np
# the return's last leg on the truth: from the last change of driving direction to the stop
for f in sys.argv[1:]:
    a=np.array([[float(v) for v in r.values()] for r in csv.DictReader(open(f))]); t=(a[:,0]-a[0,0])/1e9; v=a[:,4]; w=a[:,5]; m=a[:,6]
    mov=np.where(np.abs(v)>0.01)[0]; end=mov[-1]; s=np.sign(v[end]); k=end
    legs=[]; 
    sg=np.sign(np.where(np.abs(v)>0.01,v,0)); idx=mov; cut=[idx[0]]+[idx[i] for i in range(1,len(idx)) if sg[idx[i]]!=sg[idx[i-1]]]+[end]
    print("==",f,"end x %.3f y %.3f yaw %.1f"%(a[end,1],a[end,2],math.degrees(a[end,3])))
    for i,j in list(zip(cut,cut[1:]))[-4:]:
        q=np.arange(i,j); q=q[np.abs(v[q])>0.01]; ds=np.abs(v[q])*np.gradient(t)[q]
        big=np.abs(m[q])>=0.2326
        print("  leg %.0f-%.0f s dir %+d length %.2f m, motor max %.3f, motor at >=.2326+.0445: %.2f m, wheel abs max %.4f, wheel median there %.4f"%(t[i],t[j],sg[i],ds.sum(),np.abs(m[q]).max(),ds[np.abs(m[q])>=0.2765].sum(),np.abs(w[q]).max(),np.median(np.abs(w[q][np.abs(m[q])>=0.2765])) if (np.abs(m[q])>=0.2765).any() else 0))
