.. _lima-tango-fli:

Fli Tango device
================

This is the reference documentation of the Fli Tango device.

You can also find some useful information about prerequisite/installation/configuration in the :ref:`Fli camera plugin <camera-fli>` section.

Properties
----------

================= =============== =============== =========================================================
Property name     Mandatory       Default value   Description
================= =============== =============== =========================================================
camera_path       No              /dev/fliusb0    Camera device path
temperature_sp    No              N/A             Temperature set point in Celsius, applied at init
ext_trigger_level No              N/A             Level of external trigger input: LOW or HIGH
================= =============== =============== =========================================================

Attributes
----------

======================= ======= ======================= =========================================================
Attribute name          RW      Type                    Description
======================= ======= ======================= =========================================================
cooler_power            ro      DevDouble               Cooler power (%)
ext_trigger_level       rw      DevString               External trigger input level: LOW or HIGH
temperature_sp          rw      DevDouble               Temperature set-point (C)
temperature_ccd         ro      DevDouble               Sensor temperature (C)
temperature_base        ro      DevDouble               Base (external) temperature (C)
======================= ======= ======================= =========================================================

Commands
--------

======================= =============== ======================= ===========================================
Command name            Arg. in         Arg. out                Description
======================= =============== ======================= ===========================================
Init                    DevVoid         DevVoid                 Do not use
State                   DevVoid         DevLong                 Return the device state
Status                  DevVoid         DevString               Return the device state as a string
getAttrStringValueList  DevString:      DevVarStringArray:      Return the authorized string value list for
                        Attribute name  String value list       a given attribute name
======================= =============== ======================= ===========================================
