#include <stdio.h>
#include <sys/utsname.h>

int main(void)
{
    struct utsname info;

    printf("Hello MimicArm\n");
    fflush(stdout);                /* 先把缓冲区里的内容推出去，保证输出顺序 */

    if (uname(&info) != 0) {
        perror("uname");
        return 1;
    }

    printf("CPU Architecture: %s\n", info.machine);
    return 0;
}