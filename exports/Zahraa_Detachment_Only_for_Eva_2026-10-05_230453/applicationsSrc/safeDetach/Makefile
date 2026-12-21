CXX ?= g++
.DEFAULT_GOAL := all
CPPFLAGS += -I../../simulatorCore/src
CXXFLAGS += -std=c++17 -g -Wall -Wextra
APPDIR = ../../applicationsBin/safeDetach
OUT = $(APPDIR)/safeDetach
LDLIBS = -L../../simulatorCore/lib -lsimCatoms3D -lmuparser -lglut -lGL -lGLU -lGLEW -lpthread -ldl
.PHONY: all test test-detachment test-communication test-sequential
.PHONY: test-paired
test-paired: all
	$(CXX) -std=c++17 -Wall -Wextra -Werror tests/paired_safety_test.cpp -o $(APPDIR)/paired_safety_test
	$(APPDIR)/paired_safety_test
	python3 tests/paired_test.py
all: $(OUT)
$(OUT): main.o safeDetach.o ../../simulatorCore/lib/libsimCatoms3D.a
	mkdir -p $(APPDIR)
	$(CXX) $(LDFLAGS) -o $@ main.o safeDetach.o $(LDLIBS)
main.o safeDetach.o: safeDetach.h connectivity.h pairedSafety.h
$(APPDIR)/controller_test: tests/controller_test.cpp safeDetach.o safeDetach.h connectivity.h
	$(CXX) $(CPPFLAGS) $(CXXFLAGS) -o $@ tests/controller_test.cpp safeDetach.o $(LDLIBS)
$(APPDIR)/detachment_fault_test: tests/detachment_fault_test.cpp safeDetach.o safeDetach.h connectivity.h
	$(CXX) $(CPPFLAGS) $(CXXFLAGS) -o $@ tests/detachment_fault_test.cpp safeDetach.o $(LDLIBS)
test-detachment: all $(APPDIR)/detachment_fault_test
	python3 tests/detachment_matrix.py
test-communication: test-detachment
	python3 tests/communication_test.py
test-sequential: all
	python3 tests/sequential_test.py
test: all $(APPDIR)/controller_test
	$(CXX) -std=c++17 -Wall -Wextra -Werror tests/connectivity_test.cpp -o $(APPDIR)/connectivity_test
	$(APPDIR)/connectivity_test
	python3 tests/integration_test.py
	python3 tests/continuous_test.py
	python3 tests/explicit_target_test.py
