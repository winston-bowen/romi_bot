#pragma once

struct MotorCommandInterface
{
    enum class MotorMode: uint8_t
    {
        DriveDuty,
        DriveRps,
        Brake
    };

    MotorMode command{};
    float driveValue{};

    bool operator<(const MotorCommandInterface &rhs) const
    {
        if(*this == rhs)                        { return false; }
        else if(command < rhs.command)          { return true;  }
        else if (driveValue < rhs.driveValue)   { return true;  }
        else if (rhs.driveValue > driveValue)   { return false; }
        else if (rhs.command > command)         { return false; }
        else {return false;}
    }

    bool operator>(const MotorCommandInterface &rhs) const
    {
        return rhs < *this;
    }

    bool operator<=(const MotorCommandInterface &rhs) const
    {
        return !(rhs < *this || rhs == *this);
    }

    bool operator>=(const MotorCommandInterface &rhs) const
    {
        return !(*this < rhs || *this == rhs);
    }

    bool operator==(const MotorCommandInterface &rhs) const
    {
        return (this->command == rhs.command &&
                (std::abs(this->driveValue - rhs.driveValue) < epsilon)
        );
    }

    bool operator!=(const MotorCommandInterface &rhs) const
    {
        return !(*this == rhs);
    }

private:
    friend std::ostream& operator<< (std::ostream& stream, const MotorCommandInterface& motorData)
    {
        if(motorData.command == MotorCommandInterface::MotorMode::Brake)
        {
            stream << "Brake ";
        }
        else if(motorData.command == MotorCommandInterface::MotorMode::DriveDuty)
        {
            stream << "Drive at " + std::to_string(static_cast<int>(100 * motorData.driveValue)) + "%";
        }
        else if(motorData.command == MotorCommandInterface::MotorMode::DriveRps)
        {
            stream << "Drive at " + std::to_string(motorData.driveValue) + " Rps";
        }
        return stream;
    }

private:
    static constexpr float epsilon{0.001};
};