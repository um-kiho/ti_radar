# invoke SourceDir generated makefile for radar_mss.per4ft
radar_mss.per4ft: .libraries,radar_mss.per4ft
.libraries,radar_mss.per4ft: package/cfg/radar_mss_per4ft.xdl
	$(MAKE) -f package/cfg/radar_mss_per4ft.src/makefile.libs

clean::
	$(MAKE) -f package/cfg/radar_mss_per4ft.src/makefile.libs clean

