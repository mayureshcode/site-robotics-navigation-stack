import numpy as np
import pytest
from niihan_dashboard.geofence_manager import GeofenceManager

def box(a,b,c,d):
    return [{"x":a,"y":b},{"x":c,"y":b},{"x":c,"y":d},{"x":a,"y":d}]

def test_combined_boundary_and_no_go():
    fence=GeofenceManager()
    assert fence.set_geofence(box(0,0,10,10))[0]
    fence.set_no_go_zones([box(3,3,5,5),box(7,7,8,8)])
    assert fence.is_robot_inside(1,1,.1)
    assert not fence.is_robot_inside(4,4,.1)
    assert not fence.is_robot_inside(2.95,4,.1)
    assert not fence.is_robot_inside(-1,1,.1)
    mask=np.array(fence.keepout_mask(12,12,1.,0.,0.,0.,0.)).reshape(12,12)
    assert mask[1,1]==0 and mask[3,3]==100 and mask[11,11]==100
    fence.clear_geofence()
    assert fence.enabled and not fence.is_robot_inside(4,4)
    with pytest.raises(ValueError):
        fence.set_no_go_zones([[]])
    assert not fence.is_robot_inside(4,4)
