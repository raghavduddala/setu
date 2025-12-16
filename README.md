# setu

data bridge for robot fleet for ml

### run instructions

- First terminal - launch sim server with rpc port
```
./CarlaUE4.sh -prefernvidia -carla-rpc-port=2000
```

- Second terminal - launch data generator python module
```
python3 sensor_data.py --sensor camera.rgb --map Town02 --vehicle tesla.model3
```
