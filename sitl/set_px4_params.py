#!/usr/bin/env python3
"""Send heartbeat + PARAM_SET to PX4 SITL over its MAVLink GCS port.
Uses pymavlink dialect module directly (the local mavutil is broken).
"""
import socket, time, struct, argparse
from pymavlink.dialects.v20 import common

def heartbeat():
    mav = common.MAVLink(None); mav.srcSystem=255; mav.srcComponent=190
    return mav.heartbeat_encode(common.MAV_TYPE_GCS, common.MAV_AUTOPILOT_INVALID,
                                0,0,common.MAV_STATE_ACTIVE).pack(mav)

def param_set(name, value, typ=common.MAV_PARAM_TYPE_INT32):
    mav = common.MAVLink(None); mav.srcSystem=255; mav.srcComponent=190
    return mav.param_set_encode(1,1,name.encode(),float(value),typ).pack(mav)

def main():
    ap=argparse.ArgumentParser()
    ap.add_argument('--target',default='127.0.0.1'); ap.add_argument('--target-port',type=int,default=18570)
    ap.add_argument('--local-port',type=int,default=14550)
    ap.add_argument('--params', nargs='+', default=['COM_RC_IN_MODE=4','NAV_DLL_ACT=0','COM_ARM_MIS_REQ=0'])
    a=ap.parse_args()
    sock=socket.socket(socket.AF_INET,socket.SOCK_DGRAM); sock.setsockopt(socket.SOL_SOCKET,socket.SO_REUSEADDR,1)
    sock.bind(('127.0.0.1',a.local_port)); sock.settimeout(0.2)
    sock.sendto(heartbeat(),(a.target,a.target_port))
    time.sleep(1.0)
    for kv in a.params:
        k,v=kv.split('=',1)
        for _ in range(3):
            sock.sendto(param_set(k,v),(a.target,a.target_port))
            time.sleep(0.15)
        print('sent',k,v,flush=True)
    time.sleep(1.0)
    # print PARAM_VALUE replies if any
    try:
        while True:
            data,_=sock.recvfrom(2048)
            mav=common.MAVLink(None); mav.srcSystem=255; mav.srcComponent=190
            msg=mav.parse_char(data)
            if msg is not None and msg.get_type() in ('PARAM_VALUE','STATUSTEXT','COMMAND_ACK'):
                print(msg,flush=True)
    except socket.timeout:
        pass
    except Exception as e:
        print('read err',e)
    # keep heartbeating for a while
    t0=time.time()
    while time.time()-t0 < 5:
        sock.sendto(heartbeat(),(a.target,a.target_port)); time.sleep(0.5)
if __name__=='__main__': main()
