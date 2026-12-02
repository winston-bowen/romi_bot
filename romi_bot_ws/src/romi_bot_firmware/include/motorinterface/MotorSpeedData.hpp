

#pragma once

struct MotorSpeedData
{
    double mSpeedRadiansPerSecond;
    int mEncoderCount;

    bool operator<(const MotorSpeedData &rhs) const
    {
        if(*this == rhs)                                                  { return false; }
        else if (mSpeedRadiansPerSecond < rhs.mSpeedRadiansPerSecond)     { return true;  }
        else if (mEncoderCount < rhs.mEncoderCount)                       { return true;  }
        else if (rhs.mSpeedRadiansPerSecond > mSpeedRadiansPerSecond)     { return false; }
        else if (rhs.mEncoderCount > mEncoderCount)                       { return false; }
        else {return false;}
    }

    bool operator>(const MotorSpeedData &rhs) const
    {
        return rhs < *this;
    }

    bool operator<=(const MotorSpeedData &rhs) const
    {
        return !(rhs < *this || rhs == *this);
    }

    bool operator>=(const MotorSpeedData &rhs) const
    {
        return !(*this < rhs || *this == rhs);
    }

    bool operator==(const MotorSpeedData &rhs) const
    {
        return (this->mEncoderCount == rhs.mEncoderCount &&
                (std::abs(this->mSpeedRadiansPerSecond - rhs.mSpeedRadiansPerSecond) < epsilon)
        );
    }

    bool operator!=(const MotorSpeedData &rhs) const
    {
        return !(*this == rhs);
    }

private:
    static constexpr float epsilon{0.001};
};