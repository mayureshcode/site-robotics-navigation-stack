import pytest
from niihan_bringup.spatial_policy import validate_zones, limits_at

def zone(x0,x1,cap):
    return {"polygon":[{"x":x0,"y":0},{"x":x1,"y":0},{"x":x1,"y":2},{"x":x0,"y":2}],
            "linear_limit_mps":cap,"angular_limit_radps":.2}

def test_overlap_and_approach_margin():
    zones=validate_zones([zone(0,2,.1),zone(1,3,.04)])
    assert limits_at(zones,5,1,.3,.3,.6)==(.3,.6)
    assert limits_at(zones,-.1,1,.3,.3,.6)==(.1,.2)
    assert limits_at(zones,1.5,1,.3,.3,.6)==(.04,.2)
    assert limits_at(zones,1.5,1,.3,.02,.1)==(.02,.1)

def test_invalid_policy():
    with pytest.raises(ValueError):
        validate_zones([zone(0,2,float("nan"))])
    with pytest.raises(ValueError):
        validate_zones([zone(0,0,.2)])
