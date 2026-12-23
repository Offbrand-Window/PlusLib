################################################################################
######################### User configurable parameters #########################
# filename extensions
CEXTS:=c
ASMEXTS:=s S
CXXEXTS:=cpp c++ cc

# probably shouldn't modify these, but you may need them below
ROOT=.
FWDIR:=$(ROOT)/firmware
BINDIR=$(ROOT)/bin
SRCDIR=$(ROOT)/src
INCDIR=$(ROOT)/include

WARNFLAGS+=
# Keep local build/debug paths out of distributable objects.
# The native code and linkable symbols remain intact.
EXTRA_CFLAGS=-g0 -ffile-prefix-map="$(CURDIR)=." -ffile-prefix-map="$(HOME)=."
EXTRA_CXXFLAGS=$(EXTRA_CFLAGS)

# Set to 1 to enable hot/cold linking
USE_PACKAGE:=1

# Add libraries you do not wish to include in the cold image here
# EXCLUDE_COLD_LIBRARIES:= $(FWDIR)/your_library.a
EXCLUDE_COLD_LIBRARIES:= 

# Set this to 1 to add additional rules to compile your project as a PROS library template
IS_LIBRARY:=1
LIBNAME:=PlusLib
VERSION:=0.1.0
# PROS 4.2.x + ARM hard-float V5 ABI (4.2.1 is the source baseline).
CREATE_TEMPLATE_FLAGS += --kernels ">=4.2.1,<4.3.0"

# EXCLUDE_SRC_FROM_LIB= $(SRCDIR)/unpublishedfile.c
# this line excludes opcontrol.c and similar files
EXCLUDE_SRC_FROM_LIB+=$(foreach file, $(SRCDIR)/main,$(foreach cext,$(CEXTS),$(file).$(cext)) $(foreach cxxext,$(CXXEXTS),$(file).$(cxxext)))

# files that get distributed to every user (beyond your source archive) - add
# whatever files you want here. This line is configured to add all header files
# that are in the the include directory get exported

TEMPLATE_FILES=$(shell find include/lemlib include/pluslib -type f -name '*.hpp') $(INCDIR)/pluslib/LICENSE $(INCDIR)/fmt/*.h $(INCDIR)/fmt/LICENSE

.DEFAULT_GOAL=quick

################################################################################
################################################################################
########## Nothing below this line should be edited by typical users ###########
-include ./common.mk
