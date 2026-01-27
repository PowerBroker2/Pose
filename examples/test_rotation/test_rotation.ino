/*
You can verify with the following Python code:

```Python
from scipy.spatial.transform import Rotation as R
import numpy as np
from pprint import pprint

# intrinsic roll, pitch, yaw (deg)
rpy = [45, 10, 45]
seq = 'xyz'

rot = R.from_euler(seq, rpy, degrees=True)

pprint(rot.as_quat())
pprint(rot.as_euler(seq, True))
pprint(rot.as_matrix() @ np.array([1, 1, 1]))
```
*/

#include "Pose.h"
#include "EigenHelpers.h"




Rotation r = Rotation::identity();




void setup()
{
    Serial.begin(115200);

    Vector3f eulers;
    eulers << 45, 10, 45;

    AngleSequence seq   = AngleSequence::xyz;
    AngleUnit     units = AngleUnit::Degrees;

    r = Rotation::fromEuler(eulers, seq, units);

    printQuat(r.asQuaternion(), 8);
    Serial.println();
    printVec(r.asEuler(seq, units), 8);
    Serial.println();

    Vector3f test;
    test << 1, 1, 1;

    printVec(r * test, 8);
    Serial.println();

    Vector3d testDouble;
    testDouble << 1, 1, 1;

    printVec(r * testDouble, 8);
    Serial.println();
}




void loop()
{
    delay(1000);
}
