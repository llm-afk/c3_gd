// Offline adapter for verify_c3.py. stdin carries length-prefixed IAP PDO requests.
#define CAN_TASK_TEST
#define PDO_SIM
#include "pdo_test.c"
#ifdef _WIN32
#include <fcntl.h>
#include <io.h>
#endif

static void dump(const char *path, const void *value, size_t size)
{
    FILE *file=fopen(path,"wb");
    CHECK(file && fwrite(value,1,size,file)==size && !fclose(file));
}

static const char *stage_path, *request_path;
static void enable_irq(void) {}
static bool send_fifo(com_can_frame_t *f)
{
    const unsigned size=canfd_dlc_to_len(f->dlc);
    CHECK((f->can_id==0x501 && size==8) || (f->can_id==0x281 && size==32));
    CHECK(fwrite(f->data,1,size,stdout)==size && !fflush(stdout));
    return true;
}
const com_can_ops_t com_can_ops = {enable_irq,send_fifo};
QueueHandle_t xQueueCreateStatic(unsigned count,unsigned size,void *store,StaticQueue_t *queue)
{
    CHECK(count==RX_QUEUE_DEPTH && size==sizeof(com_can_frame_t) && store);
    return queue;
}
BaseType_t xQueueSendFromISR(QueueHandle_t q,const void *data,BaseType_t *woken)
{
    (void)q; (void)data; (void)woken;
    abort();
}
int xQueueReset(QueueHandle_t q) { (void)q; abort(); }

int xQueueReceive(QueueHandle_t q,void *out,unsigned timeout)
{
    CHECK(q==com_can_rx_queue);
    sim_step(1);
    CHECK(!enabled && !starts && axis_fb.state==AXIS_IDLE);
    if (timeout==1) return 0; // Flash completion must wake the transaction without another frame.
    CHECK(timeout==portMAX_DELAY);
    int n=getchar();
    if (n==EOF) {
        CHECK(sys_update_state()==UPDATE_RESTART && c3_request_valid(update_port.request));
        dump(stage_path,update_port.stage,update_port.request->length);
        dump(request_path,update_port.request,sizeof *update_port.request);
        exit(0);
    }
    CHECK(n==0 || n==8 || n==64);
    com_can_frame_t frame={.can_id=n ? 0x681 : 0x301, .dlc=canfd_len_to_dlc(n)};
    CHECK(fread(frame.data,1,n,stdin)==(size_t)n);
    memcpy(out,&frame,sizeof frame);
    return pdPASS;
}

int main(int argc,char **argv)
{
    CHECK(argc==3);
#ifdef _WIN32
    CHECK(_setmode(_fileno(stdin),_O_BINARY)!=-1);
    CHECK(_setmode(_fileno(stdout),_O_BINARY)!=-1);
#endif
    stage_path=argv[1];
    request_path=argv[2];
    sim_init();
    com_can_init();
    com_can_task(NULL);
    return 1;
}
