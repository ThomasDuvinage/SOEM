# robotous-ethercat-adapter SOEM interface

https://light186.com/product/robotous-ethercat-adapter/?srsltid=AfmBOopJL8lQJYx1OEmoDEAMITy1BqYIzRHfsDxD7vYKL4a4f6ZxmO4q

## Install 

```bash
git clone https://github.com/ThomasDuvinage/SOEM.git -b topic/rft_ec02_server
mkdir build && cd build
cmake .. -DCMAKE_BUILD_TYPE=Release
```

## Run

To run you need to specify which interface you're using. 

```bash
sudo ./samples/rft_ec02_server/rft_ec02_server eno1
```

## Note

By default the sensor bias is reset as the start up.
Bias can also be reset from an external client. 

