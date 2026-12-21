mkfile_path := $(abspath $(lastword $(MAKEFILE_LIST)))
current_dir := $(notdir $(patsubst %/,%,$(dir $(mkfile_path))))
APPDIR = ../../applicationsBin/$(current_dir)
SRCS = catoms3DLadderPairs.cpp catoms3DLadderPairsBlockCode.cpp
OUT = $(APPDIR)/catoms3DLadderPairs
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
.PHONY: all clean test
all: $(OUT)
$(OBJS): catoms3DLadderPairsBlockCode.h ../safeDetach/pairedSafety.h ../safeDetach/connectivity.h
.PHONY: test-guard
test-guard: $(OUT)
	$(CXX) -std=c++17 -Wall -Wextra -Werror ../safeDetach/tests/paired_safety_test.cpp -o $(APPDIR)/paired_safety_test
	$(APPDIR)/paired_safety_test
	python3 test_guard.py
$(OUT): $(OBJS) ../../simulatorCore/lib/libsimCatoms3D.a
	@mkdir -p $(APPDIR)
	$(CXX) -o $@ $(OBJS) $(LIBS)
%.o: %.cpp
	$(CXX) $(INCLUDES) $(CCFLAGS) -c $< -o $@
%.depends: %.cpp
	$(CXX) -M $(CCFLAGS) $(INCLUDES) $< > $@
test: $(OUT)
	cd $(APPDIR) && CATOMS_LADDER_TEST_REVERSE=1 ./catoms3DLadderPairs -t -c config.xml -s 100000000000
	cd $(APPDIR) && ../../applicationsSrc/catoms3DLadderPairs/validate_trace.sh ladder_pairs_trace.log config.xml --require-reverse
clean:
	rm -f $(OBJS) $(DEPS) $(OUT)
-include $(DEPS)
