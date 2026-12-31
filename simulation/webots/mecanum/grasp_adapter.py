"""Simulator-side ideal rigid attachment for a kinematic articulated rig.

Webots Connector lock mode alone is NOT evidence of a physical attachment to a
kinematic chain. This adapter preserves the current transform when reparenting
one nearby block to the tool, and restores rigid-body physics upon release.
It never supplies object coordinates to perception, navigation or arm aiming.
This is a grasp abstraction, not friction/contact validation.
"""
from __future__ import annotations
import math
import re
import cv2
import numpy as np
from ..arena.material import base_radius


def axis_angle(matrix):
    rotation=np.array([[matrix[r*4+c] for c in range(3)] for r in range(3)],dtype=float)
    vector=cv2.Rodrigues(rotation)[0].reshape(3)
    angle=float(np.linalg.norm(vector))
    return [*(vector/angle if angle>1e-12 else (0.,0.,1.)),angle]


def moved_source(node,matrix,*,dynamic,def_name):
    source=node.exportString()
    source=re.sub(r'^DEF\s+\w+\s+','',source)
    translation=[matrix[i] for i in (3,7,11)]
    rotation=axis_angle(matrix)
    # Only replace the root fields, never a nested connector's transform.
    opening=source.index('{')+1
    prefix=source[:opening]
    content=source[opening:]
    content=re.sub(r'^\s*translation\s+[-+\d.eE]+\s+[-+\d.eE]+\s+[-+\d.eE]+','',content,count=1)
    content=re.sub(r'^\s*rotation\s+[-+\d.eE]+\s+[-+\d.eE]+\s+[-+\d.eE]+\s+[-+\d.eE]+','',content,count=1)
    content=re.sub(r'\bphysics\s+Physics\s*\{[^{}]*\}','physics NULL',content)
    if dynamic:
        if 'physics NULL' in content: content=content.replace('physics NULL','physics Physics { density -1 mass .04 }',1)
        else: content=content.rsplit('}',1)[0]+' physics Physics { density -1 mass .04 }\n}'
    return ('DEF '+def_name+' '+prefix+'\n translation '+' '.join(map(str,translation))+
            '\n rotation '+' '.join(map(str,rotation))+'\n'+content)


class GraspAdapter:
    def __init__(self,rig,latch):
        self.rig,self.latch=rig,latch
        self.held=None;self.transitions=[];self.carried=set();self.requested=False
        self.codes=tuple(rig.scene['handling'].get('material_codes',(1,2,3)))
        self.radius=rig.scene['handling'].get('tray_radius_m',.074)
        self.tool=rig.s.getFromDef('ARM_TOOL')

    def getPresence(self): return self.latch.getPresence()
    def lock(self): self.requested=True
    def unlock(self): self.requested=False
    def isLocked(self): return self.held is not None

    def replenish(self):
        """Explicit assistant-referee fixture action; never move existing items.

        The disc only holds three items. New physical copies are loaded after
        the first batch is stored and the deck is empty. This is not rotation
        or a claim about the competition's unspecified replenishment timing.
        """
        from .manipulation_scene import block_source
        if self.held is not None or self.carried or any(c>6 for c in self.codes):
            raise RuntimeError('replenishment_inventory_interlock')
        layout=self.rig.layout
        centre=layout.raw_material_center
        for code in self.codes:
            p=self.rig.s.getFromDef('TASK_BLOCK_'+str(code)).getPosition()
            if math.hypot(p[0]-centre[0],p[1]-centre[1])<.18:
                raise RuntimeError('replenishment_deck_not_empty')
        originals=self.codes
        rotating=bool(self.rig.scene['handling'].get('raw_turntable'))
        parent=self.rig.s.getFromDef('TURNTABLE') if rotating else self.rig.s.getRoot()
        children=parent.getField('children')
        for item,code in zip(layout.raw_material_materials,originals):
            xy=item.initial_world_position
            if rotating:xy=(xy[0]-centre[0],xy[1]-centre[1])
            children.importMFNodeFromString(-1,block_source(code+6,code,xy,layout.colors[str(code)]['rgb'],
                dynamic=not rotating,z=.075 if rotating else .12))
        self.codes=(*originals,*(code+6 for code in originals))
        return [code+6 for code in originals]

    def retain_support(self):
        """Ideal retaining pocket after physical settling + visual confirmation.

        A teleported kinematic chassis does not supply a physical friction
        velocity to the tray. Retention is therefore explicit, never credited
        as frictional transport. Require the entire circular base on deck.
        """
        s=self.rig.s;tray=s.getFromDef('TASK_TRAY');candidates=[]
        for code in self.codes:
            if code in self.carried: continue
            node=s.getFromDef('TASK_BLOCK_'+str(code));m=node.getPose(tray)
            # Position of the bottom-face centre in the tray frame, including tilt.
            base_x, base_y = m[3] - .03*m[2], m[7] - .03*m[6]
            outer_radius = math.hypot(base_x, base_y) + base_radius()
            speed=math.sqrt(sum(v*v for v in node.getVelocity()[:3]))
            if abs(m[11]-.034)<.003 and outer_radius<self.radius and m[10]>.99 and speed<.015:
                candidates.append((code,node,m))
        if len(candidates)!=1:raise RuntimeError('tray_not_supported_or_unstable')
        code,node,m=candidates[0];before=node.getPosition();orientation=node.getOrientation()
        source=moved_source(node,m,dynamic=False,def_name='TASK_BLOCK_'+str(code))
        node.remove();tray.getField('children').importMFNodeFromString(-1,source)
        retained=s.getFromDef("TASK_BLOCK_"+str(code))
        # Retention is an explicit rigid idealization. A residual velocity
        # from settling must not continue integrating after Physics is NULL.
        retained.resetPhysics();retained.setVelocity([0.]*6)
        after=retained.getPosition();error=math.dist(before,after)
        rotation_error=math.dist(orientation,s.getFromDef('TASK_BLOCK_'+str(code)).getOrientation())
        if error>1e-6 or rotation_error>1e-6:raise RuntimeError('tray_transform_jump')
        self.carried.add(code)
        self.transitions.append({'time_s':s.getTime(),'action':'tray_retain','code':code,'world_pose_jump_m':error,'rotation_matrix_jump':rotation_error})

    def sync(self):
        s=self.rig.s;tool=self.tool
        locked=self.requested
        if locked and self.held is None:
            if not self.latch.getPresence(): raise RuntimeError('adapter_no_presence')
            candidates=[]
            for code in self.codes:
                node=s.getFromDef('TASK_BLOCK_'+str(code))
                matrix=node.getPose(tool)
                # Passive connector is +30 mm along the block's local Z.
                connector=[matrix[r*4+3]+matrix[r*4+2]*.03 for r in range(3)]
                distance=math.sqrt(sum(v*v for v in connector))
                axis_dot=sum(matrix[r*4+2]*v for r,v in enumerate((0.,0.,1.)))
                if distance<=.008 and axis_dot>=math.cos(.15):
                    candidates.append((distance,code,node,matrix))
            if len(candidates)!=1: raise RuntimeError('adapter_ambiguous_or_outside_grasp_tolerance')
            _,code,node,matrix=candidates[0]
            before=node.getPosition();orientation=node.getOrientation()
            source=moved_source(node,matrix,dynamic=False,def_name='TASK_BLOCK_'+str(code))
            node.remove();tool.getField('children').importMFNodeFromString(-1,source)
            attached=s.getFromDef("TASK_BLOCK_"+str(code))
            attached.resetPhysics();attached.setVelocity([0.]*6)
            self.held=code
            self.carried.discard(code)
            after=s.getFromDef('TASK_BLOCK_'+str(code)).getPosition()
            error=math.dist(before,after)
            rotation_error=math.dist(orientation,s.getFromDef('TASK_BLOCK_'+str(code)).getOrientation())
            self.transitions.append({'time_s':s.getTime(),'action':'attach','code':code,'world_pose_jump_m':error,'rotation_matrix_jump':rotation_error})
            if error>1e-6 or rotation_error>1e-6: raise RuntimeError('attachment_transform_jump')
        elif not locked and self.held is not None:
            code=self.held;node=s.getFromDef('TASK_BLOCK_'+str(code))
            matrix=node.getPose();before=node.getPosition();orientation=node.getOrientation()
            source=moved_source(node,matrix,dynamic=True,def_name='TASK_BLOCK_'+str(code))
            node.remove();s.getRoot().getField('children').importMFNodeFromString(-1,source)
            self.held=None
            after=s.getFromDef('TASK_BLOCK_'+str(code)).getPosition()
            error=math.dist(before,after)
            rotation_error=math.dist(orientation,s.getFromDef('TASK_BLOCK_'+str(code)).getOrientation())
            self.transitions.append({'time_s':s.getTime(),'action':'release','code':code,'world_pose_jump_m':error,'rotation_matrix_jump':rotation_error})
            if error>1e-6 or rotation_error>1e-6: raise RuntimeError('release_transform_jump')
