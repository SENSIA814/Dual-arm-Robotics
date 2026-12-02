"""Compare payload bytes against the user's original C++ encoder, without CAN."""
import json
from pathlib import Path
import subprocess
import tempfile

from openarm_motion.protocol import mit

SOURCE=Path('/home/a/Openarm/openarm_can')
CPP=r'''
#include <openarm/damiao_motor/dm_motor.hpp>
#include <openarm/damiao_motor/dm_motor_control.hpp>
#include <iomanip>
#include <iostream>
using namespace openarm::damiao_motor;
int main() {
  int type; double q,v,kp,kd;
  while(std::cin>>type>>q>>v>>kp>>kd) {
    Motor motor(static_cast<MotorType>(type),1,17);
    auto packet=CanPacketEncoder::create_mit_control_command(motor,{kp,kd,q,v,0.0});
    for(auto b:packet.data)std::cout<<std::hex<<std::setw(2)<<std::setfill('0')<<static_cast<unsigned>(b);
    std::cout<<std::endl;
  }
}
'''


def main():
    cases=[]
    for model,limits,kp,kd in [(7,[12.5,45,54],70,2.75),(3,[12.5,10,28],60,2),(1,[12.5,30,10],10,.6)]:
        for q in [-2.,-.06275272755,0.,.04,.59036466046,1.10476165007,2.4]:
            for gain in [0.,.25,1.]:cases.append((model,q,0.,kp*gain,kd*gain,limits))
    with tempfile.TemporaryDirectory(prefix='openarm_encoder_') as folder:
        folder=Path(folder);source=folder/'compare.cpp';source.write_text(CPP);binary=folder/'compare'
        subprocess.run(['g++','-std=c++17','-O2','-I'+str(SOURCE/'include'),str(source),
            str(SOURCE/'src/openarm/damiao_motor/dm_motor.cpp'),
            str(SOURCE/'src/openarm/damiao_motor/dm_motor_control.cpp'),'-o',str(binary)],check=True,capture_output=True)
        data=''.join(' '.join(map(str,c[:5]))+'\n' for c in cases)
        reference=subprocess.run([str(binary)],input=data,text=True,capture_output=True,check=True).stdout.splitlines()
        assert len(reference)==len(cases)
        for actual,(_,q,v,kp,kd,limits) in zip(reference,cases):
            assert actual==mit(1,q,v,kp,kd,limits,True)[8:16].hex(),(q,kp,kd,actual)
    report=dict(ok=True,can_opened=False,reference_source=str(SOURCE),matching_commands=len(cases))
    (Path(__file__).resolve().parents[1]/'openarm_motion_pc/log/encoder_parity.json').write_text(json.dumps(report,indent=2))
    print(json.dumps(report))


if __name__=='__main__':main()
