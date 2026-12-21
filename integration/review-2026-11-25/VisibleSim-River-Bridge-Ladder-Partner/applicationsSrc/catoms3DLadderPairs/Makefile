mkfile_path := $(abspath $(lastword $(MAKEFILE_LIST)))
current_dir := $(notdir $(patsubst %/,%,$(dir $(mkfile_path))))
APPDIR = ../../applicationsBin/$(current_dir)
SRCS = catoms3DLadderPairs.cpp AutonomousAssembly.cpp
OUT = $(APPDIR)/catoms3DLadderPairs
WIRELESS_PROBE = $(APPDIR)/wirelessIsolationProbe
GEOMETRY_TEST = $(APPDIR)/testFullLadderGeometry
NATIVE_PLANNER = $(APPDIR)/nativePairPlanner
MODULELIB = -lsimCatoms3D
OBJS = $(SRCS:.cpp=.o)
DEPS = $(SRCS:.cpp=.depends)
INCLUDES = -I. -I../../simulatorCore/src $(GLOBAL_INCLUDES)
ifeq ($(GLOBAL_LIBS),)
LIBS = -L../../simulatorCore/lib $(MODULELIB) -lglut -lGL -lGLU -lGLEW -lpthread -lm -ldl -lmuparser
else
LIBS = $(GLOBAL_LIBS) -L../../simulatorCore/lib $(MODULELIB)
endif
CCFLAGS = $(if $(GLOBAL_CCFLAGS),$(GLOBAL_CCFLAGS),-g -Wall -std=c++17 -Wsuggest-override)
.PHONY: all clean test test-observations test-full-ladder
all: $(OUT) $(NATIVE_PLANNER)
$(OUT): $(OBJS) ../../simulatorCore/lib/libsimCatoms3D.a
	@mkdir -p $(APPDIR)
	$(CXX) -o $@ $(OBJS) $(LIBS)
../../simulatorCore/lib/libsimCatoms3D.a: ../../simulatorCore/src/base/blockCode.cpp ../../simulatorCore/src/base/blockCode.h
	$(MAKE) -C ../../simulatorCore/src ../lib/libsimCatoms3D.a -j2 GLOBAL_CCFLAGS="-g -Wall -std=c++17 -DTINYXML_USE_STL -DTIXML_USE_STL"
%.o: %.cpp
	$(CXX) $(INCLUDES) $(CCFLAGS) -c $< -o $@
%.depends: %.cpp
	$(CXX) -M $(CCFLAGS) $(INCLUDES) $< > $@
$(WIRELESS_PROBE): wirelessIsolationProbe.o ../../simulatorCore/lib/libsimCatoms3D.a
	$(CXX) -o $@ $^ $(LIBS)
$(GEOMETRY_TEST): testFullLadderGeometry.o ../../simulatorCore/lib/libsimCatoms3D.a
	$(CXX) -o $@ $^ $(LIBS)
$(NATIVE_PLANNER): nativePairPlanner.o ../../simulatorCore/lib/libsimCatoms3D.a
	$(CXX) -o $@ $^ $(LIBS)
test-full-ladder: $(GEOMETRY_TEST)
	$(GEOMETRY_TEST)
test: $(OUT) $(WIRELESS_PROBE) test-full-ladder
	python3 test_adaptive.py
test-observations: test
clean:
	rm -f $(OBJS) $(DEPS) $(OUT) wirelessIsolationProbe.o wirelessIsolationProbe.depends $(WIRELESS_PROBE) testFullLadderGeometry.o testFullLadderGeometry.depends $(GEOMETRY_TEST)
-include $(DEPS) wirelessIsolationProbe.depends testFullLadderGeometry.depends nativePairPlanner.depends
