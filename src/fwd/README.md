# Forward Declarations for CommonRoad

CommonRoad modules aren't designed very well. They include *way* too much stuff, including
bad things like `using namespace std;`. To minimize the bad effects on our code,
we should forward declare CommonRoad modules as much as possible.
