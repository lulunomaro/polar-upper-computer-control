// Enumerate USB cameras only. Does not create/open handles or change acquisition.
#include <MvCameraControl.h>
#include <cstdio>
int main() {
    int status=MV_CC_Initialize();
    if(status){std::fprintf(stderr,"SDK init error %x\n",status);return 1;}
    MV_CC_DEVICE_INFO_LIST devices{};
    status=MV_CC_EnumDevices(MV_USB_DEVICE,&devices);
    if(status){std::fprintf(stderr,"SDK enumeration error %x\n",status);return 2;}
    std::puts("model\tserial\tvendor\tfirmware\tusb_protocol");
    for(unsigned i=0;i<devices.nDeviceNum;++i){
        auto& d=devices.pDeviceInfo[i]->SpecialInfo.stUsb3VInfo;
        std::printf("%s\t%s\t%s\t%s\t%u\n",d.chModelName,d.chSerialNumber,d.chVendorName,d.chDeviceVersion,d.nbcdUSB);
    }
    MV_CC_Finalize();
}
