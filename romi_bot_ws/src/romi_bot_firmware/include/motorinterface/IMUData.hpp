
#pragma once

#include <complex>

struct IMUData
{
    IMUData():
            accel_x{0.0},
            accel_y{0.0},
            accel_z{0.0},
            rot_x{0.0},
            rot_y{0.0},
            rot_z{0.0}
    {};
    IMUData(double accelX, double accelY, double accelZ, double rotX, double rotY, double rotZ):
            accel_x{accelX},
            accel_y{accelY},
            accel_z{accelZ},
            rot_x{rotX},
            rot_y{rotY},
            rot_z{rotZ}
    {};

    double accel_x;
    double accel_y;
    double accel_z;

    double rot_x;
    double rot_y;
    double rot_z;

    bool operator<(const IMUData &rhs) const
    {
        if(*this == rhs)                                                  { return false; }
        else if (accel_x < rhs.accel_x)                                   { return true;  }
        else if (accel_y < rhs.accel_y)                                   { return true;  }
        else if (accel_z < rhs.accel_z)                                   { return true;  }
        else if (rot_x < rhs.rot_x)                                       { return true;  }
        else if (rot_y < rhs.rot_y)                                       { return true;  }
        else if (rot_z < rhs.rot_z)                                       { return true;  }
        else {return false;}
    }

    bool operator>(const IMUData &rhs) const
    {
        return rhs < *this;
    }

    bool operator<=(const IMUData &rhs) const
    {
        return !(rhs < *this || rhs == *this);
    }

    bool operator>=(const IMUData &rhs) const
    {
        return !(*this < rhs || *this == rhs);
    }

    bool operator==(const IMUData &rhs) const
    {
        return ((std::abs(this->accel_x - rhs.accel_x) < epsilon) &&
                (std::abs(this->accel_y - rhs.accel_y) < epsilon) &&
                (std::abs(this->accel_z - rhs.accel_z) < epsilon) &&
                (std::abs(this->rot_x - rhs.rot_x) < epsilon) &&
                (std::abs(this->rot_y - rhs.rot_y) < epsilon) &&
                (std::abs(this->rot_z - rhs.rot_z) < epsilon)
        );
    }

    bool operator!=(const IMUData &rhs) const
    {
        return !(*this == rhs);
    }

private:
    static constexpr float epsilon{0.001};
};