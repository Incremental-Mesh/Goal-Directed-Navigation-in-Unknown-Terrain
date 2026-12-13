CC = g++  
ERR =  -Wall -Werror -Wextra
OPT1 = -O3 -flto -fuse-linker-plugin 
CFLAGS = -std=c++17 $(ERR) $(OPT1)

OBJECTS = obj/heap.o obj/searching.o obj/structs.o obj/testing.o obj/search_params.o
HEADERS = include/rassert.hpp include/common.hpp include/astar.hpp include/heap.hpp include/searching.hpp include/structs.hpp include/search_params.hpp

OBJECTS += obj/incremental.o obj/mpaa.o obj/dstar_extra_lite.o
HEADERS += include/incremental.hpp include/mpaa.hpp include/dstar_extra_lite.hpp
OBJECTS += obj/mesh_graph.o obj/mesh_astar.o obj/mesh_dstar.o
HEADERS += include/mesh_graph.hpp

OUTPUT = mesh_astar
.DEFAULT_GOAL := $(OUTPUT)

$(OBJECTS): obj/%.o  : src/%.cpp $(HEADERS) | obj
	$(CC) $(CFLAGS) -I include -c  $< -o $@

$(OUTPUT): $(OBJECTS)
	$(CC) $(CFLAGS) -I include -o $@ $(OBJECTS)

obj: 
	mkdir -p obj
	mkdir -p res

clean:
	rm -rf obj
	rm -rf $(OUTPUT)
