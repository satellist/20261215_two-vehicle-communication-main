/* 雙擊就能開前車控制台的小啟動器（Nautilus 不會執行資料夾裡的 .desktop / .sh）。
 * 放在 20261210_f1_oldcar/ 這一層，會執行同一層的 start_console.sh。
 * 編譯（在 20261210_f1_oldcar/ 執行）：gcc -O2 -o "F1TENTH控制台" src/car_console/launcher/launcher.c */
#include <libgen.h>
#include <limits.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <unistd.h>

int main(void) {
    char self[PATH_MAX];
    ssize_t n = readlink("/proc/self/exe", self, sizeof(self) - 1);
    if (n < 0) { perror("readlink"); return 1; }
    self[n] = '\0';
    char script[PATH_MAX];
    snprintf(script, sizeof(script), "%s/start_console.sh", dirname(self));
    if (access(script, X_OK) != 0) { perror(script); return 1; }
    setsid();
    execl("/bin/bash", "bash", script, (char *)NULL);
    perror("execl");
    return 1;
}
