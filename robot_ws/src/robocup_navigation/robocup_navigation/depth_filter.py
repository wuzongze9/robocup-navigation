"""Vectorized PointCloud2 geometry; no ROS or hardware at import."""
import math
import numpy as np


def xyz_samples(data,width,height,point_step,row_step,fields,big_endian=False,stride=4):
    if min(width,height,point_step,row_step,stride)<=0 or row_step<width*point_step or len(data)<row_step*height:
        raise ValueError("Invalid PointCloud2 layout")
    offsets={field.name:field.offset for field in fields if field.name in ('x','y','z') and field.datatype==7 and field.count==1}
    if len(offsets)!=3 or any(v<0 or v+4>point_step for v in offsets.values()):raise ValueError("XYZ float32 fields required")
    arrays=[]
    for name in ('x','y','z'):
        view=np.ndarray((height,width),dtype=('>' if big_endian else '<')+'f4',buffer=data,offset=offsets[name],strides=(row_step,point_step))
        arrays.append(view[::stride,::stride].reshape(-1))
    return np.stack(arrays,axis=1).astype(np.float64)


def rotation_matrix(q):
    values=np.asarray(q,dtype=float);norm=float(np.linalg.norm(values))
    if not np.isfinite(values).all() or norm<1e-9:raise ValueError("Invalid quaternion")
    x,y,z,w=values/norm
    return np.array([[1-2*(y*y+z*z),2*(x*y-z*w),2*(x*z+y*w)],
                     [2*(x*y+z*w),1-2*(x*x+z*z),2*(y*z-x*w)],
                     [2*(x*z-y*w),2*(y*z+x*w),1-2*(x*x+y*y)]])


def reduce_points(points,translation,quaternion,min_range=.25,max_range=2.5,min_height=.03,max_height=.6,leaf=.04,max_points=6000,clear_max_range=None):
    if not 0<min_range<max_range or not 0<=min_height<max_height or leaf<=0 or max_points<1:raise ValueError("Invalid filter bounds")
    clear_max_range=max_range if clear_max_range is None else clear_max_range
    if clear_max_range<max_range:raise ValueError("Clearing range must cover marking range")
    points=np.asarray(points,dtype=float).reshape((-1,3))
    distance=np.linalg.norm(points,axis=1)
    points=points[np.isfinite(points).all(axis=1)&(distance>=min_range)&(distance<=clear_max_range)]
    if len(points)==0:return np.empty((0,3),dtype=np.float32),np.empty((0,3),dtype=np.float32)
    base=points@rotation_matrix(quaternion).T+np.asarray(translation,dtype=float)
    if not np.isfinite(base).all():raise ValueError("Invalid transform")
    # Publish original sensor coordinates: costmap ray origins stay at camera.
    # Marking rejects floor/overhead; clearing keeps observed background rays.
    mark=(base[:,2]>=min_height)&(base[:,2]<=max_height)&(np.linalg.norm(points,axis=1)<=max_range)
    def sample(p):
        if len(p)==0:return np.empty((0,3),dtype=np.float32)
        _,indexes=np.unique(np.floor(p/leaf).astype(np.int64),axis=0,return_index=True)
        p=p[np.sort(indexes)]
        if len(p)>max_points:p=p[::math.ceil(len(p)/max_points)]
        return np.asarray(p,dtype=np.float32)
    return sample(points[mark]),sample(points)


def image_xyz_samples(data,width,height,step,encoding,big_endian,k,stride=4):
    """Project unrectified zero-distortion depth using its measured intrinsics."""
    types={'16UC1':('u2',.001),'32FC1':('f4',1.)}
    if encoding not in types:raise ValueError('Unsupported depth encoding')
    kind,scale=types[encoding];dtype=np.dtype(('>' if big_endian else '<')+kind)
    if min(width,height,step,stride)<=0 or step<width*dtype.itemsize or len(data)<step*height:raise ValueError('Invalid depth image layout')
    k=np.asarray(k,dtype=float).reshape(3,3)
    if not np.isfinite(k).all() or k[0,0]<=0 or k[1,1]<=0 or not np.allclose(k[[0,1,2,2],[1,0,0,1]],0) or not np.isclose(k[2,2],1):raise ValueError('Invalid camera intrinsics')
    if not 0<=k[0,2]<width or not 0<=k[1,2]<height:raise ValueError('Camera intrinsics do not match image')
    depth=np.ndarray((height,width),dtype=dtype,buffer=data,strides=(step,dtype.itemsize))[::stride,::stride].astype(float)*scale
    depth[~np.isfinite(depth)|(depth<=0)]=np.nan
    v,u=np.meshgrid(np.arange(0,height,stride),np.arange(0,width,stride),indexing='ij')
    return np.column_stack([((u-k[0,2])*depth/k[0,0]).ravel(),((v-k[1,2])*depth/k[1,1]).ravel(),depth.ravel()])


def approved_depth_config(config_path, marker_path=None):
    """A vehicle calibration record applies only to the exact measured config."""
    from pathlib import Path
    import json,hashlib
    marker=Path(marker_path) if marker_path is not None else Path.home()/'.config/robocup-navigation/depth_calibration.json'
    try:
        record=json.loads(marker.read_text(encoding='utf-8'))
        return bool(isinstance(record,dict) and type(record.get('schema')) is int and record['schema']==1 and record.get('approved') is True and record.get('config_sha256')==hashlib.sha256(Path(config_path).read_bytes()).hexdigest())
    except (OSError,ValueError,TypeError):return False
