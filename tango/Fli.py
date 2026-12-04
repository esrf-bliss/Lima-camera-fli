############################################################################
# This file is part of LImA, a Library for Image Acquisition
#
# Copyright (C) : 2009-2011
# European Synchrotron Radiation Facility
# BP 220, Grenoble 38043
# FRANCE
#
# This is free software; you can redistribute it and/or modify
# it under the terms of the GNU General Public License as published by
# the Free Software Foundation; either version 3 of the License, or
# (at your option) any later version.
#
# This software is distributed in the hope that it will be useful,
# but WITHOUT ANY WARRANTY; without even the implied warranty of
# MERCHANTABILITY or FITNESS FOR A PARTICULAR PURPOSE.  See the
# GNU General Public License for more details.
#
# You should have received a copy of the GNU General Public License
# along with this program; if not, see <http://www.gnu.org/licenses/>.
############################################################################
#=============================================================================
#
# file :        Fli.py
#
# description : Python source for the Fli and its commands.
#                The class is derived from Device. It represents the
#                CORBA servant object which will be accessed from the
#                network. All commands which can be executed on the
#                Pilatus are implemented in this file.
#
# project :     TANGO Device Server
#
# copyleft :    European Synchrotron Radiation Facility
#               BP 220, Grenoble 38043
#               FRANCE
#
#=============================================================================
#         (c) - Bliss - ESRF
#=============================================================================
#
from tango import AttrWriteType, DevState
from tango.server import Device, attribute, command, device_property

from lima import core
from lima import fli as FliAcq
from lima.server import AttrHelper

_ExtTriggerLevel = {"LOW": 0, "HIGH": 1}


def _iface(self):
    return _FliInterface


class Fli(Device):
    core.DEB_CLASS(core.DebModule.DebModApplication, "LimaCCDs")

    # used by getAttrStringValueList
    __ExtTriggerLevel = _ExtTriggerLevel

    # ------------------------------------------------------------------
    #    Device properties
    # ------------------------------------------------------------------
    camera_path = device_property(dtype=str, doc="Camera device path")
    temperature_sp = device_property(dtype=float, doc="Temperature set point in Celsius")
    ext_trigger_level = device_property(
        dtype=str, doc='level of external trigger input ("LOW"/"HIGH")'
    )

    @core.DEB_MEMBER_FUNCT
    def init_device(self):
        Device.init_device(self)
        self.set_state(DevState.ON)
        if self.temperature_sp:
            _FliInterface.setTemperatureSP(self.temperature_sp)
        if self.ext_trigger_level:
            _FliInterface.setExtTriggerLevel(
                _ExtTriggerLevel[self.ext_trigger_level.upper()]
            )

    @command(dtype_in=str, dtype_out=(str,))
    @core.DEB_MEMBER_FUNCT
    def getAttrStringValueList(self, attr_name):
        return AttrHelper.get_attr_string_value_list(self, attr_name)

    # ------------------------------------------------------------------
    #    Attributes
    # ------------------------------------------------------------------
    _cooler_power_fget, _ = AttrHelper.make_fget_fset("cooler_power", _iface)
    cooler_power = attribute(
        dtype=float,
        access=AttrWriteType.READ,
        unit="%",
        format="%1f",
        doc="cooler power (%)",
        fget=_cooler_power_fget,
    )

    _ext_trigger_level_fget, _ext_trigger_level_fset = AttrHelper.make_fget_fset(
        "ext_trigger_level", _iface, enum=_ExtTriggerLevel
    )
    ext_trigger_level_attr = attribute(
        name="ext_trigger_level",
        dtype=str,
        access=AttrWriteType.READ_WRITE,
        unit="N/A",
        doc="external trigger input level, see manual for usage LOW or HIGH",
        fget=_ext_trigger_level_fget,
        fset=_ext_trigger_level_fset,
    )

    # temperatures: SP/CCD suffixes are not title-cased, so explicit accessors
    temperature_sp_attr = attribute(
        name="temperature_sp",
        dtype=float,
        access=AttrWriteType.READ_WRITE,
        unit="C",
        format="%1f",
        doc="temperature set-point (C)",
        fget=lambda self: _FliInterface.getTemperatureSP(),
        fset=lambda self, value: _FliInterface.setTemperatureSP(value),
    )

    temperature_ccd = attribute(
        dtype=float,
        access=AttrWriteType.READ,
        unit="C",
        format="%1f",
        doc="sensor temperature (C)",
        fget=lambda self: _FliInterface.getTemperatureCCD(),
    )

    temperature_base = attribute(
        dtype=float,
        access=AttrWriteType.READ,
        unit="C",
        format="%1f",
        doc="base (external) temperature (C)",
        fget=lambda self: _FliInterface.getTemperatureBase(),
    )


# ----------------------------------------------------------------------------
# Plugins
# ----------------------------------------------------------------------------
_FliCam = None
_FliInterface = None


def get_control(camera_path="/dev/fliusb0", **keys):
    global _FliCam
    global _FliInterface

    print("FLI camera path: ", camera_path)

    if _FliCam is None:
        _FliCam = FliAcq.Camera(camera_path)
        _FliInterface = FliAcq.Interface(_FliCam)
    return core.CtControl(_FliInterface)


def get_tango_specific_class_n_device():
    return Fli.TangoClassClass, Fli
