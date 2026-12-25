
### 12/22
로스 퍼블리셔, pointcloud2 데이터 필드 이외의 부분 뼈대잡기

## 12/23
심플 라이다 시뮬레이터 (직선 레이케스트)

## 12.24
원통형 맵 안에 있는 라이다 시뮬레이션

    - 거리별로 강도 변경
    
    - 0도부터 스윕하며 idx별 수평 수직각을 계산하며 레이케스팅구현
    
    - 장애물 or 동적 시뮬레이션은 아직 구현 안됨

![LiDAR_Simulation](./바닥없는원통.png)

# 12.25

    구체형 장애물 추가

    바닥, 벽, 구체 방정식 토대로 최소 충돌 좌표로 시뮬레이션

    참고 문헌

    - 광선 - 원기둥 교차 공식

    https://www.pbr-book.org/3ed-2018/Shapes/Cylinders

    - 광선 - 구(장애물) 교차 공식

    https://www.pbr-book.org/3ed-2018/Shapes/Spheres
    
![LiDAR_Simulation](./장애물과내부.png)
![LiDAR_Simulation](./외부시점.png)

