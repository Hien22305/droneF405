#include <Arduino.h>
#include <math.h>
#include "ParameterManager.h"
#include "PositionController.h"
#include "AltitudeController.h"
namespace {
    float fromScaled(int16_t value, float scale)
    {
        return static_cast<float>(value) / scale;
    }
}
namespace ParameterManager {
    bool validAltitudePacket(const RadioProtocol::AltitudeConfigPacket& p)
    {
        if(p.magic!=RadioProtocol::ALT_CONFIG_MAGIC||!p.revision)return false;
        const float values[]={p.kpPos,p.kpVel,p.kiVel,p.kdVel,p.piScale,p.dScale};
        const float maxima[]={15,20,50,5,2,4};
        for(unsigned i=0;i<6;++i)
            if(!isfinite(values[i])||values[i]<0||values[i]>maxima[i])return false;
        return true;
    }
    bool applyAltitudePacket(const RadioProtocol::AltitudeConfigPacket& p)
    {
        if(!validAltitudePacket(p))return false;
        AltitudeController::setTuning(p);
        return true;
    }
    void applyPidPacket(
        const RadioProtocol::PidConfigPacket& packet,
        PidTuningState& pid
    )
    {
        pid.rollRateKp = constrain(fromScaled(packet.rollRateKp, RadioProtocol::RATE_KP_SCALE), 0.0f, 10.0f);
        pid.rollRateKi = constrain(fromScaled(packet.rollRateKi, RadioProtocol::RATE_KI_SCALE), 0.0f, 100.0f);
        pid.rollRateKd = constrain(fromScaled(packet.rollRateKd, RadioProtocol::RATE_KD_SCALE), 0.0f, 0.20f);
        pid.rollAngleKp = constrain(fromScaled(packet.rollAngleKp, RadioProtocol::ANGLE_KP_SCALE), 0.0f, 15.0f);

        pid.pitchRateKp = constrain(fromScaled(packet.pitchRateKp, RadioProtocol::RATE_KP_SCALE), 0.0f, 10.0f);
        pid.pitchRateKi = constrain(fromScaled(packet.pitchRateKi, RadioProtocol::RATE_KI_SCALE), 0.0f, 100.0f);
        pid.pitchRateKd = constrain(fromScaled(packet.pitchRateKd, RadioProtocol::RATE_KD_SCALE), 0.0f, 0.20f);
        pid.pitchAngleKp = constrain(fromScaled(packet.pitchAngleKp, RadioProtocol::ANGLE_KP_SCALE), 0.0f, 15.0f);

        pid.yawRateKp = constrain(fromScaled(packet.yawRateKp, RadioProtocol::RATE_KP_SCALE), 0.0f, 10.0f);
        pid.yawRateKi = constrain(fromScaled(packet.yawRateKi, RadioProtocol::RATE_KI_SCALE), 0.0f, 100.0f);

        pid.revision = packet.revision;
        pid.received = true;
    }
    bool validPositionPacket(const RadioProtocol::PositionConfigPacket& p)
    {
        const float values[] = {p.Kp_Pos_XY, p.Kp_Vel_XY, p.Kp_Pilot_Vel_XY,
                                p.Ki_Vel_XY, p.Kd_Vel_XY, p.K_BRAKE_XY};
        for (float value : values)
            if (!isfinite(value) || value < 0.0f || value > 10.0f) return false;
        return true;
    }
    bool applyPositionPacket(const RadioProtocol::PositionConfigPacket& p,
                             PositionTuningState& tuning)
    {
        if(!validPositionPacket(p))return false;
        tuning.Kp_Pos_XY = p.Kp_Pos_XY;
        tuning.Kp_Vel_XY = p.Kp_Vel_XY;
        tuning.Kp_Pilot_Vel_XY = p.Kp_Pilot_Vel_XY;
        tuning.Ki_Vel_XY = p.Ki_Vel_XY;
        tuning.Kd_Vel_XY = p.Kd_Vel_XY;
        tuning.K_BRAKE_XY = p.K_BRAKE_XY;
        tuning.revision = p.revision;
        tuning.received = true;
        PositionController::setTuning(tuning);
        return true;
    }
}
