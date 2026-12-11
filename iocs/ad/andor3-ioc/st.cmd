#!../../../target/debug/andor3-ioc
#============================================================
# st.cmd — ADAndor3 IOC for an Andor SDK3 camera (Zyla, Neo, iStar)
#
# Mirrors iocs/andor3IOC/iocBoot/iocAndor3/st.cmd from upstream ADAndor3.
#
# Usage:
#   cargo run -p andor3-ioc -- iocs/ad/andor3-ioc/st.cmd
#   CAMERA=SFT-1000 cargo run -p andor3-ioc -- iocs/ad/andor3-ioc/st.cmd
#     runs it on the SDK's camera simulator.
#============================================================

# Prefix for all records
epicsEnvSet("PREFIX", "13ANDOR3:")
# The port name for the detector
epicsEnvSet("PORT",   "ANDOR")
# The camera: auto opens the only one attached that is not one of the SDK's
# simulators (SIMCAM CMOS, serials SFT-1000 and SFT-1001) or held by another
# port of this IOC, and fails with none, several, or a device it cannot
# identify; a serial number opens that camera. An index also selects a
# camera, but the simulators follow any real one, so with none attached
# index 0 is a simulator and the IOC would run on synthetic frames.
epicsEnvSet("CAMERA", "$(CAMERA=auto)")
# The queue size for all plugins
epicsEnvSet("QSIZE",  "21")
# The maximim image width; used for row profiles in the NDPluginStats plugin
epicsEnvSet("XSIZE",  "2592")
# The maximim image height; used for column profiles in the NDPluginStats plugin
epicsEnvSet("YSIZE",  "2160")
# The maximum number of time seried points in the NDPluginStats plugin
epicsEnvSet("NCHANS", "2048")
# The maximum number of frames buffered in the NDPluginCircularBuff plugin
epicsEnvSet("CBUFFS", "500")
# Template-internal `include` lines (andor3.template includes ADBase.template)
# resolve through the db search path.
epicsEnvSet("EPICS_DB_INCLUDE_PATH", "$(ADCORE)/db")

# andor3Config(const char *portName, const char *cameraSerial, int maxBuffers,
#              size_t maxMemory, int priority, int stackSize,
#              int maxFrames)
andor3Config("$(PORT)", "$(CAMERA)", 0, 0, 0, 0, 100)
dbLoadRecords("$(ADANDOR3)/db/andor3.template", "P=$(PREFIX),R=cam1:,PORT=$(PORT),ADDR=0,TIMEOUT=1")

# Create a standard arrays plugin
NDStdArraysConfigure("Image1", 5, 0, "$(PORT)", 0, 0)
# Make NELEMENTS in the following be a little bigger than 2048*2048
# Use the following command for 32-bit images.  This is needed for 32-bit detectors or for 16-bit detectors in acccumulate mode if it would overflow 16 bits
#dbLoadRecords("$(ADCORE)/db/NDStdArrays.template", "P=$(PREFIX),R=image1:,PORT=Image1,ADDR=0,TIMEOUT=1,NDARRAY_PORT=$(PORT),TYPE=Int32,FTVL=LONG,NELEMENTS=5600000")
# Use the following command for 16-bit images.  This can be used for 16-bit detector as long as accumulate mode would not result in 16-bit overflow
dbLoadRecords("$(ADCORE)/db/NDStdArrays.template", "P=$(PREFIX),R=image1:,PORT=Image1,ADDR=0,TIMEOUT=1,NDARRAY_PORT=$(PORT),TYPE=Int16,FTVL=SHORT,NELEMENTS=5600000")

# Load all other plugins using commonPlugins.cmd
< $(ADCORE)/ioc/commonPlugins.cmd
set_requestfile_path("$(ADANDOR3)")
set_requestfile_path("$(ADANDOR3)/db")
set_savefile_path("$(ADANDOR3)/autosave")

#asynSetTraceMask("$(PORT)",0,9)
asynSetTraceIOMask("$(PORT)",0,4)

iocInit()

# save things every thirty seconds
create_monitor_set("auto_settings.req", 30,"P=$(PREFIX)")
#asynSetTraceMask($(PORT), 0, 255)
