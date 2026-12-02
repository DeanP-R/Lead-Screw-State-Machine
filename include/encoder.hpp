void setEncoderPosition(long position);
long getEncoderPosition();
void readEncoder();
void initialiseEncoder();

bool consumeEncoderOverflow();
bool zeroEncoderIfAt(long expected);


// AVR ISRs and the host overflow scenario share the same saturating operation.
inline bool encoderPositionCanStep(int32_t position, int8_t step)
{
    return !((step > 0 && position == INT32_MAX) || (step < 0 && position == INT32_MIN));
}
