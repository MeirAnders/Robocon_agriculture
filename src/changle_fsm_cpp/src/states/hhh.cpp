#include <chrono>
#include <string>
#include <thread>

#include <yasmin/blackboard.hpp>
#include <yasmin/state.hpp>
#include <yasmin/types.hpp>

#include "yasmin/logs.hpp"


class BarState: public yasmin::State{
    public:
        BarState():yasmin::State({"outcome3"}){

        }
}