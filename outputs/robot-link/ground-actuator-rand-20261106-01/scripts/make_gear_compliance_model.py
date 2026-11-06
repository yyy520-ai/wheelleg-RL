import re, sys, shutil, os
src="/sessions/compassionate-pensive-shannon/mnt/RL/模型/local_mveopfa7_g1s23n_mjcf_stl/robot.ground-scene.xml"
x=open(src,encoding='utf-8').read()
k=float(sys.argv[1]); dmp=float(sys.argv[2]); out=sys.argv[3]
for n in ("1","2"):
    # real wheel joint renamed; a rotor body (sibling, same frame) carries the original name, so actuators/obs/friction hit the rotor
    m=re.search(r'(<body name="%s腿轮" (pos="[^"]*" euler="[^"]*")>)'%n, x)
    rotor='<body name="rotor_%s" %s><joint name="%s腿轮_joint" type="hinge" pos="0 0 0" axis="0 0 1" actuatorfrcrange="-2.8 2.8" actuatorfrclimited="true" /><inertial pos="0 0 0" mass="0.001" diaginertia="1e-8 1e-8 1e-8" /></body>'%(n,m.group(2),n)
    x=x.replace(m.group(1), rotor+m.group(1),1)
    x=x.replace('<joint name="%s腿轮_joint" type="hinge" pos="0 0 0" axis="0 0 1" actuatorfrcrange="-2.8 2.8" actuatorfrclimited="true" />\n'%n, '<joint name="wheelbody_%s_joint" type="hinge" pos="0 0 0" axis="0 0 1" />\n'%n,1) if False else x
# rename the second occurrence (the real wheel joint) of each name
for n in ("1","2"):
    tag='<joint name="%s腿轮_joint" type="hinge" pos="0 0 0" axis="0 0 1" actuatorfrcrange="-2.8 2.8" actuatorfrclimited="true" />'%n
    i=x.index(tag); j=x.index(tag,i+1)
    x=x[:j]+'<joint name="wheelbody_%s_joint" type="hinge" pos="0 0 0" axis="0 0 1" />'%n+x[j+len(tag):]
ten='<tendon>'+''.join('<fixed name="gear_%s" stiffness="%g" damping="%g" springlength="0"><joint joint="%s腿轮_joint" coef="1"/><joint joint="wheelbody_%s_joint" coef="-1"/></fixed>'%(n,k,dmp,n,n) for n in "12")+'</tendon>'
x=x.replace('<equality>',ten+'<equality>',1)
d=os.path.dirname(src)
open(out,'w',encoding='utf-8').write(x)
