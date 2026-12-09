classdef CruiseMode < Simulink.IntEnumType
    enumeration
        DoNothing    (0)
        Accelerate   (1)
        Decelerate   (2)
        Hard_Braking (3)
        Stop         (4)
    end
end