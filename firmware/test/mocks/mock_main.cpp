#include <stdio.h>
#include <unistd.h>
void setup();
void loop();
int main() {
  setvbuf(stdout, NULL, _IOLBF, 0);
  setup();
  for (;;) { loop(); usleep(300); }
}
