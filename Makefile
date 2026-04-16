CXX = g++
CXXFLAGS = -std=c++11 -pthread `pkg-config gtkmm-3.0 --cflags`
LDFLAGS = `pkg-config gtkmm-3.0 --libs`

TARGET = client
OBJS = main.o gui.o wifibot.o socket.o order.o odometry.o

all: $(TARGET)

$(TARGET): $(OBJS)
	$(CXX) -o $(TARGET) $(OBJS) $(LDFLAGS)

main.o: main.cpp gui.h
	$(CXX) -c main.cpp -o main.o $(CXXFLAGS)

gui.o: gui.cpp gui.h wifibot.h
	$(CXX) -c gui.cpp -o gui.o $(CXXFLAGS)

wifibot.o: wifibot.cpp wifibot.h order.h socket.h odometry.h
	$(CXX) -c wifibot.cpp -o wifibot.o $(CXXFLAGS)

socket.o: socket.cpp socket.h
	$(CXX) -c socket.cpp -o socket.o $(CXXFLAGS)

order.o: order.cpp order.h
	$(CXX) -c order.cpp -o order.o $(CXXFLAGS)

odometry.o: odometry.cpp odometry.h
	$(CXX) -c odometry.cpp -o odometry.o $(CXXFLAGS)

clean:
	rm -f $(OBJS) $(TARGET)

.PHONY: all clean