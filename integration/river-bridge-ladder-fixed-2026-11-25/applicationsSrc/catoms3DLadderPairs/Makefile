mkfile_path := $(abspath $(lastword $(MAKEFILE_LIST)))
current_dir := $(notdir $(patsubst %/,%,$(dir $(mkfile_path))))
APPDIR = ../../applicationsBin/$(current_dir)
SRCS = catoms3DLadderPairs.cpp AutonomousAssembly.cpp liveSafetyRender.cpp
OUT = $(APPDIR)/catoms3DLadderPairs
WIRELESS_PROBE = $(APPDIR)/wirelessIsolationProbe
GEOMETRY_TEST = $(APPDIR)/testFullLadderGeometry
HISTORY_TEST = $(APPDIR)/testMissionHistory
SOURCE_TEST = $(APPDIR)/testSourceSafety
DISPLAY_TEST = $(APPDIR)/testLiveSafety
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
CCFLAGS = $(if $(GLOBAL_CCFLAGS),$(GLOBAL_CCFLAGS),-O2 -g -Wall -std=c++17 -DTINYXML_USE_STL -DTIXML_USE_STL -Wsuggest-override)
.PHONY: all clean test test-observations test-full-ladder test-history test-source test-live-safety test-live-safety-integration test-safety-faults test-city test-city-return test-all test-fixtures test-auditor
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
$(HISTORY_TEST): testMissionHistory.cpp missionHistory.h
	@mkdir -p $(APPDIR)
	$(CXX) -std=c++17 -O2 -Wall -Wextra -Werror testMissionHistory.cpp -o $@
test-history: $(HISTORY_TEST)
	$(HISTORY_TEST)
$(SOURCE_TEST): testSourceSafety.cpp sourceSafety.h
	@mkdir -p $(APPDIR)
	$(CXX) -std=c++17 -O2 -Wall -Wextra -Werror testSourceSafety.cpp -o $@
test-source: $(SOURCE_TEST)
	$(SOURCE_TEST)
$(DISPLAY_TEST): testLiveSafety.cpp liveSafety.h
	@mkdir -p $(APPDIR)
	$(CXX) -std=c++17 -O2 -Wall -Wextra -Werror -pthread testLiveSafety.cpp -o $@
test-live-safety: $(DISPLAY_TEST)
	$(DISPLAY_TEST)
test-live-safety-integration: all test-live-safety
	python3 test_live_safety.py
.PHONY: test-rerouting test-city-rerouting
test-rerouting: all
	python3 test_moving_obstacle.py
	python3 test_rerouting.py
test-city-rerouting: all
	python3 test_rerouting.py --city
	python3 test_rerouting.py --city-late
test-full-ladder: $(GEOMETRY_TEST)
	$(GEOMETRY_TEST)
test-fixtures:
	python3 test_adaptive.py --check-fixtures
test-auditor:
	python3 test_trace_auditor.py
test: all $(WIRELESS_PROBE) test-full-ladder test-history test-source test-live-safety test-fixtures test-auditor
	python3 test_adaptive.py
	python3 test_safety_faults.py
test-safety-faults: all test-fixtures
	python3 test_safety_faults.py
test-city: all test-full-ladder test-history test-source test-fixtures test-auditor
	python3 test_adaptive.py --suite city
test-city-return: all test-full-ladder test-history test-source test-fixtures test-auditor
	python3 test_adaptive.py --suite city-return
test-all: all $(WIRELESS_PROBE) test-full-ladder test-history test-source test-live-safety test-fixtures test-auditor
	python3 test_adaptive.py --suite all
	python3 test_safety_faults.py
test-observations: test
clean:
	rm -f $(OBJS) $(DEPS) $(OUT) wirelessIsolationProbe.o wirelessIsolationProbe.depends $(WIRELESS_PROBE) testFullLadderGeometry.o testFullLadderGeometry.depends $(GEOMETRY_TEST) nativePairPlanner.o nativePairPlanner.depends $(NATIVE_PLANNER) $(HISTORY_TEST) $(SOURCE_TEST) $(DISPLAY_TEST)
-include $(DEPS) wirelessIsolationProbe.depends testFullLadderGeometry.depends nativePairPlanner.depends
