/*
 * MOZA PHF (Pedal Haptic Feedback) device driver
 *
 * This driver sends haptic effects to the MOZA PHF control box over
 * serial (CDC-ACM). One device entry corresponds to one effect on one pedal.
 *
 * Supported effects: ABS, TyreLock, TyreSlip, Engine, Gear
 * Suspension (slot 8) is NOT supported yet — requires position stream.
 */

#ifndef MOZA_PHF_H
#define MOZA_PHF_H

#include "../simdevice.h"
#include "../../helper/confighelper.h"
#include "../../simulatorapi/simapi/simapi/simdata.h"

/* SerialDevice is defined in simdevice.h which is included above */

/**
 * Initialize a MOZA PHF serial device.
 *
 * Opens the port, drains input, sends a stop frame for this slot.
 *
 * @param serialdevice  The serial device struct
 * @param portdev       Path to the serial device
 * @return              0 on success, negative on error
 */
int moza_phf_init(SerialDevice *serialdevice, const char *portdev);

/**
 * Update callback for MOZA PHF device.
 *
 * Called every tick (typically 60 fps). Streams set frames while
 * the effect is active; sends a stop on transition to inactive.
 *
 * @param this     The SimDevice
 * @param simdata  Current telemetry
 * @return         0 on success
 */
int moza_phf_update(SimDevice *this, SimData *simdata);

/**
 * Free callback for MOZA PHF device.
 *
 * Sends a blocking stop frame and closes the port.
 *
 * @param this  The SimDevice
 * @return      0 on success
 */
int moza_phf_free(SimDevice *this);

/**
 * Setup PHF-specific fields during device initialization.
 *
 * @param sd  SerialDevice being initialized
 * @param ds  DeviceSettings from config
 * @param he  HapticEffect settings
 */
void moza_phf_setup(SerialDevice *sd, DeviceSettings *ds, HapticEffect *he);

#endif /* MOZA_PHF_H */
