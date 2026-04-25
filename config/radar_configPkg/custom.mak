## THIS IS A GENERATED FILE -- DO NOT EDIT
.configuro: .libraries,er4ft linker.cmd package/cfg/radar_mss_per4ft.oer4ft

# To simplify configuro usage in makefiles:
#     o create a generic linker command file name 
#     o set modification times of compiler.opt* files to be greater than
#       or equal to the generated config header
#
linker.cmd: package/cfg/radar_mss_per4ft.xdl
	$(SED) 's"^\"\(package/cfg/radar_mss_per4ftcfg.cmd\)\"$""\"C:/Users/umkih/radar_60ghz_awr6843/config/radar_configPkg/\1\""' package/cfg/radar_mss_per4ft.xdl > $@
	-$(SETDATE) -r:max package/cfg/radar_mss_per4ft.h compiler.opt compiler.opt.defs
