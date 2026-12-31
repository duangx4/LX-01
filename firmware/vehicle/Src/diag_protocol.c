/* ZDT gen2 manual V1.0.5 pp68-74. Emm units only; no write function codes. */
#include "diag_protocol.h"
#include "bridge_wire.h"
#include "bridge_rx.h"
#include "vehicle_motion_safety.h"
#include "vehicle_drive_mix.h"
#include "vehicle_zdt_adapter.h"
#include "vehicle_zdt_frame.h"
#include "vehicle_drive_pipeline.h"
#include <string.h>
static const DiagRead fields[] = {
    {"version",0x1F,6}, {"voltage",0x24,4}, {"phase",0x27,4},
    {"encoder",0x31,4}, {"speed",0x35,5}, {"position",0x36,7},
    {"error",0x37,7}, {"state",0x3A,3}
};
const DiagRead *diag_read_find(const char *name)
{
    for (unsigned int i=0; i<sizeof fields/sizeof fields[0]; ++i)
        if (!strcmp(name,fields[i].name)) return &fields[i];
    return 0;
}
int diag_decode(const DiagRead *field, const uint8_t *d, uint32_t n, DiagValue *out)
{
    if (!field || !d || !out || n!=field->length || d[0]!=field->code || d[n-1]!=0x6B) return 0;
    out->aux=0;
    switch(field->code) {
    case 0x1F: out->value=((uint32_t)d[1]<<8)|d[2]; out->aux=((uint32_t)d[3]<<8)|d[4]; break;
    case 0x24: case 0x27: case 0x31: out->value=((uint32_t)d[1]<<8)|d[2]; break;
    case 0x35:
        if(d[1]>1) return 0;
        out->value=((uint32_t)d[2]<<8)|d[3];
        if(d[1]) out->value=-out->value;
        break;
    case 0x36: case 0x37:
        if(d[1]>1) return 0;
        out->value=((uint32_t)d[2]<<24)|((uint32_t)d[3]<<16)|((uint32_t)d[4]<<8)|d[5];
        if(d[1]) out->value=-out->value;
        break;
    case 0x3A: out->value=d[1]; break;
    default: return 0;
    }
    return 1;
}
int diag_protocol_selftest(void)
{
    const struct {const char *field; uint8_t d[8]; uint32_t n; int64_t expected; uint32_t aux;} vectors[] = {
        {"version",{0x1F,0,0xCE,0x23,0x14,0x6B},6,206,0x2314},
        {"voltage",{0x24,0x2D,0xBC,0x6B},4,11708,0},
        {"phase",{0x27,0x03,0xE8,0x6B},4,1000,0},
        {"encoder",{0x31,0xFF,0xFF,0x6B},4,65535,0},
        {"speed",{0x35,1,0,5,0x6B},5,-5,0},
        {"position",{0x36,0,0,2,0,0,0x6B},7,131072,0},
        {"error",{0x37,1,0,0,0,8,0x6B},7,-8,0},
        {"state",{0x3A,0x83,0x6B},3,0x83,0},
        {"position",{0x36,1,0xFF,0xFF,0xFF,0xFF,0x6B},7,-4294967295LL,0}
    };
    DiagValue out;
    for(unsigned int i=0;i<sizeof vectors/sizeof vectors[0];++i) {
        const DiagRead *field=diag_read_find(vectors[i].field);
        if(!diag_decode(field,vectors[i].d,vectors[i].n,&out) || out.value!=vectors[i].expected || out.aux!=vectors[i].aux) return 0;
        if(diag_decode(field,vectors[i].d,vectors[i].n-1,&out)) return 0;
        uint8_t bad[8]; memcpy(bad,vectors[i].d,8); bad[vectors[i].n-1]=0;
        if(diag_decode(field,bad,vectors[i].n,&out)) return 0;
        memcpy(bad,vectors[i].d,8); bad[0]^=1;
        if(diag_decode(field,bad,vectors[i].n,&out)) return 0;
    }
    uint8_t bad_sign[]={0x35,2,0,5,0x6B};
    if(diag_decode(diag_read_find("speed"),bad_sign,5,&out)) return 0;
    BridgeRx rx;
    BridgeWireFrame frame;
    uint8_t wire[19] = {
        0xA5, 1, BRIDGE_WIRE_MOTION, 0x11, 0, 0, 0, 0xD2, 4, 0, 0, 3,
        1, 2, 3, 0, 0, 0, 0
    };
    uint32_t crc = bridge_wire_crc32(wire, 15);
    wire[15] = (uint8_t)crc; wire[16] = (uint8_t)(crc >> 8);
    wire[17] = (uint8_t)(crc >> 16); wire[18] = (uint8_t)(crc >> 24);
    bridge_rx_init(&rx, 160U);
    for (unsigned int i = 0; i < sizeof wire; ++i)
        if (bridge_rx_feed(&rx, wire[i], 100U, &frame) == 1) {
            if (!bridge_rx_tick(&rx, 259U) || bridge_rx_tick(&rx, 261U) ||
                rx.accepted != 1U || rx.rejected != 0U) return 0;
            return diag_read_find("motion")==0 && bridge_wire_selftest() &&
                   vehicle_motion_safety_selftest() && vehicle_drive_mix_selftest() &&
                   vehicle_zdt_adapter_selftest() && vehicle_zdt_frame_selftest() &&
                   vehicle_drive_pipeline_selftest();
        }
    return 0;
}
