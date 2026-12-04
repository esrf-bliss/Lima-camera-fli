.. _camera-fli:

Finger Lakes Instrumentation Microline camera plugin
----------------------------------------------------

.. image:: microline.png

Introduction
````````````
FLI supplies cameras to more than 50 countries for life science imaging, veterinary radiology, astronomy, forensics, transmission electron microscopy, and a wide range of other applications. Our on-site staff includes a talented group of mechanical, electrical, and software engineers.
FLI provides a two Software Development Tool (SDK) for both Windows and Linux.

This plugin supports FLI cameras (e.g. Microline) on Linux, through the FLI SDK (libfli) over USB.

Prerequisites
`````````````

Installation & Module configuration
````````````````````````````````````

Follow the generic instructions in :ref:`build_installation`. If using CMake directly, add the following flag:

.. code-block:: sh

  -DLIMACAMERA_FLI=true

For the Tango server installation, refers to :ref:`tango_installation`.

Initialisation and Capabilities
````````````````````````````````

Implementing a new plugin for new detector is driven by the LIMA framework but the developer has some freedoms to choose which standard and specific features will be made available. This section is supposed to give you the correct information regarding how the camera is exported within the LIMA framework.

Camera initialisation
......................

The camera is initialized by the :cpp:class:`Fli::Camera` object, built with the camera device path
(e.g. ``/dev/fliusb0``). The constructor opens the camera on USB, reads its model, serial number, revisions,
pixel size and array area, then applies a default configuration: binning 1x1, full image area, 16-bit
image depth, shutter closed and normal (light) frame type.

Some camera specific methods are available:

 set/getTemperatureSP(): temperature set-point (Celsius)

 getTemperatureCCD(), getTemperatureBase(): sensor and base (external) temperatures

 getCoolerPower(): cooler power (%)

 set/getExtTriggerLevel(): external trigger input level, 0 (LOW) or 1 (HIGH)

Std capabilites
................

This plugin has been implemented in respect of the mandatory capabilites but with some limitations which
are due to the camera and SDK features.

* HwDetInfo

  getCurrImageType/getDefImageType(): the default image type is Bpp16.

  setCurrImageType(): Bpp8 and Bpp16 are supported.

* HwSync

  get/setTrigMode(): the supported modes are IntTrig, IntTrigMult and ExtTrigMult.

Optional capabilites
........................

In addition to the standard capabilities, a shutter control, a hardware ROI and a hardware binning are available.

* HwShutter

  setMode(): only ShutterAutoFrame and ShutterManual modes are supported.

* HwRoi

  There is no restriction for the ROI setting.

* HwBin

  The maximum binning is 16x16.

Configuration
`````````````

 Plug your USB camera on any USB port of the computer, that's it !


How to use
````````````
This is a python code example for a simple test:

.. code-block:: python

  from lima import core, fli

  cam = fli.Camera('/dev/fliusb0')
  hwint = fli.Interface(cam)
  ct = core.CtControl(hwint)

  acq = ct.acquisition()

  # setting new file parameters and autosaving mode
  saving=ct.saving()

  pars=saving.getParameters()
  pars.directory='/buffer/lcb18012/opisg/test_lima'
  pars.prefix='test1_'
  pars.suffix='.edf'
  pars.fileFormat=core.CtSaving.EDF
  pars.savingMode=core.CtSaving.AutoFrame
  saving.setParameters(pars)

  # set accumulation mode

  acq_pars= acq.getPars()

  #0-normal,1-concatenation,2-accumu
  acq_pars.acqMode = 2
  acq_pars.accMaxExpoTime = 0.05
  acq_pars.acqExpoTime =1
  acq_pars.acqNbFrames = 1

  acq.setPars(acq_pars)
  # here we should have 21 accumalated images per frame
  print acq.getAccNbFrames()

  # now ask for 2 sec. exposure and 10 frames
  acq.setAcqExpoTime(2)
  acq.setNbImages(10)

  ct.prepareAcq()
  ct.startAcq()

  # wait for last image (#9) ready
  lastimg = ct.getStatus().ImageCounters.LastImageReady
  while lastimg !=9:
    time.sleep(1)
    lastimg = ct.getStatus().ImageCounters.LastImageReady

  # read the first image
  im0 = ct.ReadImage(0)
