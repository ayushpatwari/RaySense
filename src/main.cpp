#include "raysense/application.hpp"

#include <exception>
#include <iostream>

int main()
{
    try
    {
        raysense::Application application;
        return application.run();
    }
    catch (const std::exception& error)
    {
        std::cerr << "RaySense: " << error.what() << '\n';
        return 1;
    }
}
