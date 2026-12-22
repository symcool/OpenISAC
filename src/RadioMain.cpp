#include <exception>
#include <iostream>

int openisac_main(int argc, char* argv[]);

int main(int argc, char* argv[]) {
    try {
        return openisac_main(argc, argv);
    } catch (const std::exception& error) {
        std::cerr << "Error: " << error.what() << '\n';
    } catch (...) {
        std::cerr << "Error: unknown exception\n";
    }
    return -1;
}
