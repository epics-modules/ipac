# Makefile
TOP = ..
include $(TOP)/configure/CONFIG

HTMLS_DIR = .
HTMLS += IP520.html
HTMLS += IP520Release.html

DBD += IP520.dbd

INC += IP520Ext.h

FILE_TYPE += IOCSH
INSTALL_IOCSH = $(INSTALL_LOCATION)/iocsh
IOCSH += ip520.iocsh

LIBSRCS_vxWorks += ip520.c

LIBRARY_IOC_vxWorks = IP520
IP520_LIBS += Ipac

include $(TOP)/configure/RULES
