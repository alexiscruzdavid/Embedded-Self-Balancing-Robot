#pragma once

class MotorPairController;
class ReceiverBase;
class ScreenBase;


class ButtonsBase {
public:
    virtual ~ButtonsBase() = default;
    virtual void update(MotorPairController& motor_pair_controller, const ReceiverBase& receiver, ScreenBase* screen) = 0;
};
