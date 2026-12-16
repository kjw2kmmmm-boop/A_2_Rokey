# Ridgeback M0609 청소 도구 및 상부 하우징 에셋 (`ryu_packages`)

`ridgeback_m0609.usd`에 추가·교체된 상부 하우징(`upper_housing`)과 청소 도구(`mop`, `wet_extractor`) 메쉬 및 물리/조인트 구성 안내입니다.

## 파일 구성

- `../ridgeback_m0609.usd`: `upper_housing`, `mop`, `wet_extractor`가 통합 적용된 작업 본체 USD
- `../ridgeback_m0609_origin.usd`: 교체 전 원본 `ridgeback_m0609.usd` 백업
- `resources/meshes/`:
  - `upper_housing.stl` / `upper_housing.usd`: 양쪽 거치 홈과 U자 가이드 브래킷이 포함된 상부 하우징
  - `mop_head.stl` / `mop_head.usd`: 대걸레 헤드 (저마찰 `MopHeadLowFriction` 재질 포함)
  - `mop_handle.stl` / `mop_handle.usd`: 대걸레 손잡이 대
  - `vaccum_head.stl` / `vaccum_head.usd`: 습식 청소기 흡입 헤드
  - `vacuum_handle.stl` / `vacuum_handle.usd`: 습식 청소기 손잡이 대
- `../../../../scripts/arm_ik_target_demo.py`: 뷰포트에서 `/World/IKTarget`을 드래그해 M0609 그리퍼(TCP) IK를 테스트하는 스크립트

## USD Prim 및 물리/조인트 구조 (`ridgeback_m0609.usd`)

### 1. 상부 하우징 (`/ridgeback/base_link/upper_housing`)
- `base_link` 자식으로 배치되어 별도 `RigidBody` 없이 본체(`175 kg`)와 일체로 동작
- `node_/mesh_`에 `PhysicsCollisionAPI` + `PhysicsMeshCollisionAPI` (`convexDecomposition`) 적용 (양쪽 거치 홈 공간 유지)

### 2. 대걸레 (`/World/mop`) & 습식 청소기 (`/World/wet_extractor`)
로봇팔로 집어 바닥에서 사용할 수 있도록 `/ridgeback` 밖(`/World` 아래)에 배치되어 있습니다.

- **헤드 (`mop_head/node_/mesh_`, `vaccum_head/node_/mesh_`)**:
  - `RigidBody`, `Mass` (`0.4 kg`), `Collider` (`convexDecomposition`)
  - 저마찰 Physics Material (`/World/mop/mop_head/Looks/MopHeadLowFriction`: `staticFriction=0.05`, `dynamicFriction=0.05`, `frictionCombineMode=min`) 바인딩
  - `KeepUprightJoint` (`PhysicsJoint`): `body0` 비움(World), `rotX`/`rotY` 잠금으로 바닥에서 헤드가 뒤집히지 않고 평평하게 유지
- **손잡이 대 (`mop_handle/node_/mesh_`, `vacuum_handle/node_/mesh_`)**:
  - `RigidBody`, `Mass` (`0.4 kg`), `Collider` (`convexDecomposition`), 높은 `AngularDamping`으로 과도한 흔들림 억제
- **헤드-대 연결 (`SphericalJoint`)**:
  - `axis = Z`, `coneAngle0Limit = 35°`, `coneAngle1Limit = 35°`, `collisionEnabled = False`

### 3. 주행 중 넘어짐 방지 락 (`LockToBaseJoint`)
주행/대기 중 관성으로 도구가 홈 밖으로 넘어지지 않도록 각각 `FixedJoint`가 걸려 있습니다.

- `/World/mop/LockToBaseJoint` (`body0=/ridgeback/base_link`, `body1=/World/mop/mop_handle/node_/mesh_`)
- `/World/wet_extractor/LockToBaseJoint` (`body0=/ridgeback/base_link`, `body1=/World/wet_extractor/vacuum_handle/node_/mesh_`)

> **청소 스크립트 작성 시 참고**: 두 락 조인트는 기본값이 `Joint Enabled = True`입니다. 로봇팔로 도구를 잡기 직전에 `isaac_common.physics_utils.set_joint_enabled(stage, path, False)`로 락을 해제한 뒤 들어 올려야 합니다.
