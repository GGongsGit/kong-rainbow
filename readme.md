시뮬레이터 SETUP 절차

<img width="1324" height="905" alt="image" src="https://github.com/user-attachments/assets/d73d71a7-9948-4910-b365-0593f95ad89a" />

[ubuntu PC - 시뮬레이터 가동]
1. ubuntu 시스템 준비
   hostname -I 명령어 실행 후 address 확인 "192.168.21.128"
2. ubuntu 시스템에 DOCKER를 이용해서 Rainbow Robotics 시뮬레이션 환경 setup  
   https://hub.docker.com/r/rainbowroboticsofficial/rby1-sim
   상기 site에서 guide 하는데로 docker 설치
   1) xhost +local:docker
   2) sudo apt update
      sudo apt install -y docker docker-compose-v2 # install docker cmpose
   3) docker compose -f docker-compose.sim.yaml up   #container run

3. GUI 창을 띄울 수 있게 허용 (VM 화면의 터미널에서 실행)
   xhost +local:docker

4. 시뮬레이터 실행 (지금 쓰는 M 모델 이미지)
   sudo docker run --rm -it --name rby1-sim -e DISPLAY=$DISPLAY -v /tmp/.X11-unix:/tmp/.X11-unix -p 50051:50051 rainbowroboticsofficial/rby1-sim:0.10.6-m_v1.3

-------------------------------------------------------------------------------------------------------------------------------------------------------------------


<img width="1901" height="1030" alt="image" src="https://github.com/user-attachments/assets/8322f132-11cc-4c0b-a458-2d30100dd42d" />

[로봇 직접 제어 PC - Python 프로그램 구동]
1. RBY1 SDK 설치
2. "rby1_GUI_테스트_Demo.py" 프로그램 실행 (연결 및 ① 초기화 버튼 클릭)
   ※ 시뮬레이터가 가동되고 있는 ubuntu 시스템에서 ip address 확인해서 python 프로그램 CODE에서 IP ADDESS 수정


ubuntu 실행 후 시뮬레이터를 띄우기 위해서는 
   상기 3번과 4번 명령을 수행 해야 됨 



