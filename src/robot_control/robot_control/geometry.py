"""Table XY -> planning-frame LINK pose. No ROS, no writes to hardware.
Record the same planning link at suction contact above each reference.
Table and planning frame must share the vertical direction.
"""
import math

def check(site):
    if not site['calibration_id'] or not site['frame'] or not site['link']:
        raise ValueError('missing frame/link/calibration')
    for k,n in [('O',3),('X',3),('Y',3),('q_xyzw',4),('link_to_tip_xy',2),('home',3)]:
        if len(site[k])!=n or not all(math.isfinite(v) for v in site[k]):
            raise ValueError('invalid '+k)
    a,b,c=site['O'],site['X'],site['Y']
    err=site['anchor_tol_m']
    if not (0 < err < .01):raise ValueError('anchor tolerance')
    if any(abs(math.dist(p,q)-e)>err for p,q,e in
           [(a,b,.15),(a,c,.15),(b,c,math.sqrt(2)*.15)]):
        raise ValueError('anchor lengths; table is 150 mm x 150 mm')
    if max(abs(a[2]-p[2]) for p in (b,c))>err:
        raise ValueError('non-horizontal table')
    if (b[0]-a[0])*(c[1]-a[1])-(b[1]-a[1])*(c[0]-a[0])<=0:
        raise ValueError('reflected table axes')
    if abs(math.hypot(*site['q_xyzw'])-1)>.0001:raise ValueError('quaternion not unit')
    if abs(site['home'][2]-site['travel_z'])>1e-6:raise ValueError('home must be at travel height')
    for k in ['pick_z','first_z','pitch','travel_z','gap','place_x','place_y']:
        if not math.isfinite(site[k]):raise ValueError(k)
    if site['pitch']<=0 or site['gap']<=0 or site['travel_z'] < max(
            site['pick_z'],site['first_z']+site['pitch']*3)+site['gap']:
        raise ValueError('height/clearance')
    if not (.17<=site['place_x']<=.27 and 0<=site['place_y']<=.11):
        raise ValueError('check collection centre, template assumes bottom edges aligned')

def link_pose(site,x,y,z,angle):
    # X-Y projected onto the closest in-plane rotation of the two measured axes.
    a,b,c=site['O'],site['X'],site['Y']
    phi=math.atan2((b[1]-a[1])-(c[0]-a[0]),(b[0]-a[0])+(c[1]-a[1]))
    co,si=math.cos(phi),math.sin(phi)
    dx,dy=site['link_to_tip_xy'] # in planning frame at the reference attitude
    r,s=math.cos(angle),math.sin(angle)
    px=a[0]+co*x-si*y+dx-(r*dx-s*dy)
    py=a[1]+si*x+co*y+dy-(s*dx+r*dy)
    # Quaternion R_z(angle) * q0. The measured link z includes the tool offset.
    i,j,k,w=site['q_xyzw']
    h,t=math.cos(angle/2),math.sin(angle/2)
    return (px,py,z,h*i-t*j,h*j+t*i,h*k+t*w,h*w-t*k)

def path(site,g):
    from .core import Station, invalid, waypoints
    check(site)
    if abs(g.delta_yaw_rad)>1.e-9 and site.get('yaw_verified') is not True:
        raise ValueError('yaw is disabled until the TCP offset and rotation have been verified')
    cfg=Station(calibration_id=site['calibration_id'],place_x=site['place_x'],place_y=site['place_y'],
                z_pick=site['pick_z'],z_first=site['first_z'],pitch=site['pitch'],z_travel=site['travel_z'])
    # Offline geometry only: no live clock check. A real server rechecks timestamp at admission.
    reason=invalid(g,cfg,g.stamp_ns)
    if reason:raise ValueError(reason)
    home=(*site['home'],*site['q_xyzw'])
    seq=[('OBSERVE',home)]
    for phase,x,y,z,angle in waypoints(g,cfg):
        seq.append((phase,link_pose(site,x,y,z,angle)))
    if abs(g.delta_yaw_rad)>1.e-9:
        seq.append(('RESET_YAW',link_pose(site,g.place_x_m,g.place_y_m,cfg.z_travel,0.)))
    seq.append(('CLEAR',home))
    return seq
