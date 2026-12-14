// Algorithm.c

#include <avr/io.h>
#include <avr/interrupt.h>
#include <avr/eeprom.h>
#include <stdlib.h>
#include "SysTick.h"
#include "switch.h"
#include "StepMotor.h"
#include "Sensor.h"
#include "LED.h"
#include "Algorithm.h"

unsigned int StandardSensor[3]; // 벽 기준값 저장 배열 (0 전방, 1 좌측, 2 우측)
unsigned int ref_leftSensor, ref_rightSensor; // 중앙 자세 좌우 기준값 저장 변수
static int prevErr = 0; // 직전 치우침 저장 변수
static uint8_t prevCase = ADJ_NONE; // 직전 보정 방식 저장 변수

static const unsigned char ModeLED[MODE_NUM] = {LED1, LED2, LED3, LED4, LED1 | LED4, LED2 | LED4}; // 모드별 표시 LED 정의

int Maze[MAZE_Y][MAZE_X] = {0}; // 칸별 벽 정보 저장 지도 (글로벌 좌표 기준 비트)
int current_x = START_X; // 현재 x 좌표
int current_y = START_Y; // 현재 y 좌표
int current_heading = HEAD_N; // 현재 바라보는 방향 (출발 시 북쪽)

static void WaitMs(uint32_t ms) // ms 단위 대기 함수
{
    uint32_t start = Millis(); // 대기 시작 시각 저장
    while ((Millis() - start) < ms); // 지정 시간 경과 대기
}

static void ShowMode(unsigned char mode) // 현재 모드 LED 표시 함수
{
    LED_OFF(LED_ALL); // 전체 소등
    LED_ON(ModeLED[mode]); // 현재 모드 LED 점등
}

static void ClearSwitch(void) // 남아 있는 스위치 입력 제거 함수
{
    SW1(); // 1번 스위치 상태 초기화
    SW2(); // 2번 스위치 상태 초기화
}

static unsigned int ReadSensorAvg(uint8_t si) // 평균 필터 적용 센서값 반환 함수
{
    unsigned int sum = 0; // 합계 초기화
    uint8_t i; // 반복 횟수 변수
    for (i = 0; i < (1 << FILTER_T); i++) sum += readSensor(si); // 8회 누적
    return sum >> FILTER_T; // 평균값 반환
}

static void SendValue(const char *name, unsigned int value) // 항목 이름과 값 UART 전송 함수
{
    char buffer[8]; // 숫자 문자열 버퍼
    utoa(value, buffer, 10); // 10진 문자열 변환
    UART1_SendString(name); // 항목 이름 전송
    UART1_SendString(buffer); // 값 전송
    UART1_SendString(" "); // 구분 공백 전송
}

static void WaitMotorDone(void) // 동작 완료 또는 버튼 입력까지 대기 함수
{
    char s1, s2; // 스위치 입력 상태 변수
    ClearSwitch(); // 출발 전 입력 제거
    while (MotorIsBusy()) // 남은 스텝 존재 시 반복
    {
        s1 = SW1(); // 1번 스위치 확인
        s2 = SW2(); // 2번 스위치 확인
        if (s1 == TRUE || s2 == TRUE) // 주행 중 버튼 입력
        {
            MotorPause(); // 즉시 정지
            break; // 모드 대기 복귀
        }
    }
}

static char WaitSW2(void) // SW2 입력 대기 함수 (SW1 입력 시 취소)
{
    while (1) // 입력 대기 반복
    {
        if (SW1() == TRUE) return FALSE; // 보정 취소 반환
        if (SW2() == TRUE) return TRUE; // 측정 진행 반환
    }
}

static void ModeMotorTest(void) // Mode 1 모터 테스트 함수
{
    WaitMs(START_DELAY_MS); // 출발 전 대기
    MotorForward(BLOCK_MM * (TEST_BLOCK + 1)); // 반블럭 가속, 3블럭 등속, 반블럭 감속 주행
    WaitMotorDone(); // 주행 완료 대기
}

static void ModeSensorTest(void) // Mode 2 센서 테스트 함수
{
    uint32_t last = Millis() - SENSOR_PERIOD_MS; // 첫 전송 즉시 실행
    unsigned int front, left, right; // 센서 평균값
    char s1, s2; // 스위치 입력 상태 변수
    ClearSwitch(); // 시작 전 입력 제거
    while (1) // 센서값 전송 반복
    {
        s1 = SW1(); // 1번 스위치 확인
        s2 = SW2(); // 2번 스위치 확인
        if (s1 == TRUE || s2 == TRUE) break; // 버튼 입력 시 종료
        if ((Millis() - last) >= SENSOR_PERIOD_MS) // 전송 주기 도달
        {
            last = Millis(); // 전송 시각 갱신
            front = ReadSensorAvg(FRONT_SENSOR); // 전방 평균값 측정
            left = ReadSensorAvg(LEFT_SENSOR); // 좌측 평균값 측정
            right = ReadSensorAvg(RIGHT_SENSOR); // 우측 평균값 측정
            SendValue("F:", front); // 전방값 전송
            SendValue("L:", left); // 좌측값 전송
            SendValue("R:", right); // 우측값 전송
            UART1_SendString("\r\n"); // 줄바꿈 전송
            LED_OFF(LED_ALL); // 벽 표시 초기화
            if (left > TH_LEFT) LED_ON(LED1); // 좌측 벽 표시
            if (front > TH_FRONT) LED_ON(LED2); // 전방 벽 표시
            if (right > TH_RIGHT) LED_ON(LED3); // 우측 벽 표시
        }
    }
}

static void SaveCal(void) // Mode 3 보정값 EEPROM 저장 함수 (전원 차단 후 유지)
{
    uint16_t addr = EE_CAL_ADDR + 1; // 보정값 저장 주소
    eeprom_update_block(StandardSensor, (void *)addr, sizeof(StandardSensor)); // 전방, 좌측, 우측 벽 기준값 저장
    addr += sizeof(StandardSensor); // 다음 저장 주소
    eeprom_update_block(&ref_leftSensor, (void *)addr, sizeof(ref_leftSensor)); // 중앙 좌측 기준값 저장
    addr += sizeof(ref_leftSensor); // 다음 저장 주소
    eeprom_update_block(&ref_rightSensor, (void *)addr, sizeof(ref_rightSensor)); // 중앙 우측 기준값 저장
    eeprom_update_byte((uint8_t *)EE_CAL_ADDR, EE_CAL_MAGIC); // 저장 완료 표시
}

static void LoadCal(void) // Mode 3 보정값 EEPROM 읽기 함수 (저장값 없으면 0 유지, Mode 3 필요)
{
    uint16_t addr = EE_CAL_ADDR + 1; // 보정값 저장 주소
    if (eeprom_read_byte((uint8_t *)EE_CAL_ADDR) != EE_CAL_MAGIC) return; // 저장 보정값 없음
    eeprom_read_block(StandardSensor, (const void *)addr, sizeof(StandardSensor)); // 전방, 좌측, 우측 벽 기준값 읽기
    addr += sizeof(StandardSensor); // 다음 저장 주소
    eeprom_read_block(&ref_leftSensor, (const void *)addr, sizeof(ref_leftSensor)); // 중앙 좌측 기준값 읽기
    addr += sizeof(ref_leftSensor); // 다음 저장 주소
    eeprom_read_block(&ref_rightSensor, (const void *)addr, sizeof(ref_rightSensor)); // 중앙 우측 기준값 읽기
}

static void ModeCalibration(void) // Mode 3 보정 함수
{
    LED_OFF(LED_ALL); // 전체 소등
    if (!WaitSW2()) return; // 그림 1 위치 입력 대기
    StandardSensor[0] = ReadSensorAvg(FRONT_SENSOR); // 전방 벽 기준값 저장
    LED_ON(LED1); // 1단계 완료 표시
    if (!WaitSW2()) return; // 그림 2 위치 입력 대기
    StandardSensor[1] = ReadSensorAvg(LEFT_SENSOR); // 좌측 벽 기준값 저장
    LED_ON(LED2); // 2단계 완료 표시
    if (!WaitSW2()) return; // 그림 3 위치 입력 대기
    StandardSensor[2] = ReadSensorAvg(RIGHT_SENSOR); // 우측 벽 기준값 저장
    LED_ON(LED3); // 3단계 완료 표시
    if (!WaitSW2()) return; // 그림 4 위치 입력 대기
    ref_leftSensor = ReadSensorAvg(LEFT_SENSOR); // 중앙 좌측 기준값 저장
    ref_rightSensor = ReadSensorAvg(RIGHT_SENSOR); // 중앙 우측 기준값 저장
    LED_ON(LED4); // 4단계 완료 표시
    SaveCal(); // 보정값 EEPROM 저장 (전원 차단 후 Mode 3 생략 가능)

    UART1_SendString("CAL "); // 보정 결과 머리말 전송
    SendValue("F:", StandardSensor[0]); // 전방 기준값 전송
    SendValue("L:", StandardSensor[1]); // 좌측 기준값 전송
    SendValue("R:", StandardSensor[2]); // 우측 기준값 전송
    SendValue("CL:", ref_leftSensor); // 중앙 좌측 기준값 전송
    SendValue("CR:", ref_rightSensor); // 중앙 우측 기준값 전송
    UART1_SendString("\r\n"); // 줄바꿈 전송
    WaitMs(CAL_HOLD_MS); // 완료 표시 유지
}

void Save_map(int front, int left, int right, int heading) // 로봇 기준 벽 정보 글로벌 좌표 변환 저장 함수
{
    int localWalls = (front << 0) | (right << 1) | (left << 3); // 로봇 기준 벽 비트 (전방 0, 우측 1, 좌측 3)
    int globalWalls = ((localWalls << heading) | (localWalls >> (4 - heading))) & 0x0F; // 바라보는 방향만큼 회전한 글로벌 벽 비트
    int globalMask = ((LOCAL_MASK << heading) | (LOCAL_MASK >> (4 - heading))) & 0x0F; // 이번에 측정한 방향 비트 (후방 제외)

    if (current_x < 0 || current_x >= MAZE_X || current_y < 0 || current_y >= MAZE_Y) return; // 지도 범위 밖 저장 방지
    Maze[current_y][current_x] = Maze[current_y][current_x] | globalWalls | (globalMask << KNOWN_SHIFT) | VISIT; // 벽은 한 번 보이면 유지 (열림으로 덮어쓰기 X), 측정 완료, 방문 표시 갱신
}

void Update_heading(char turn) // 회전 후 바라보는 방향 갱신 함수
{
    if (turn == 'L') current_heading = (current_heading + 3) % 4; // 좌회전 시 반시계 방향
    else if (turn == 'R') current_heading = (current_heading + 1) % 4; // 우회전 시 시계 방향
    else if (turn == 'B') current_heading = (current_heading + 2) % 4; // 180도 회전 시 반대 방향
}

void Update_position(int heading) // 1블럭 이동 후 현재 좌표 갱신 함수
{
    if (heading == HEAD_N) current_y++; // 북쪽 이동
    else if (heading == HEAD_E) current_x++; // 동쪽 이동
    else if (heading == HEAD_S) current_y--; // 남쪽 이동
    else if (heading == HEAD_W) current_x--; // 서쪽 이동
}

static void ResetMap(void) // 지도, 좌표, 방향 초기화 함수
{
    uint8_t x, y; // 지도 좌표 변수
    for (y = 0; y < MAZE_Y; y++) // 전체 행 반복
        for (x = 0; x < MAZE_X; x++) Maze[y][x] = 0; // 전체 칸 벽 정보 초기화
    current_x = START_X; // 출발점 x 좌표
    current_y = START_Y; // 출발점 y 좌표
    current_heading = HEAD_N; // 출발 방향 북쪽 (출발 시 바라보는 방향 기준)
}

static void SaveCenter(uint8_t wall) // 블럭 중앙 벽 정보 지도 저장 함수
{
    Save_map((wall & WALL_FRONT) != 0, (wall & WALL_LEFT) != 0, (wall & WALL_RIGHT) != 0, current_heading); // 전방, 좌측, 우측 벽 저장
}

static void SendChars(char c, uint8_t n) // 같은 문자 n번 UART 전송 함수
{
    while (n--) UART1_Transmit(c); // 지정 횟수 전송
}

static char HexChar(int v) // 0 ~ 15 값 16진 문자 반환 함수
{
    return (v < 10) ? ('0' + v) : ('A' + v - 10); // 16진 문자 변환
}

static int Visited(int x, int y) // 지도 범위 안 측정 블럭 여부 반환 함수
{
    if (x < 0 || x >= MAZE_X || y < 0 || y >= MAZE_Y) return 0; // 지도 범위 밖
    return (Maze[y][x] & VISIT) != 0; // 측정 블럭 여부 반환
}

static int HasWall(int x, int y, int bit) // 칸 경계 벽 유무 반환 함수 (측정한 쪽 칸 값 사용, 미측정 경계는 측정 블럭 쪽만 벽 표시)
{
    int dir = (bit == WALL_N) ? HEAD_N : (bit == WALL_E) ? HEAD_E : (bit == WALL_S) ? HEAD_S : HEAD_W; // 벽 비트 방향 번호
    int nx = x + ((dir == HEAD_E) ? 1 : (dir == HEAD_W) ? -1 : 0); // 이웃 블럭 x 좌표
    int ny = y + ((dir == HEAD_N) ? 1 : (dir == HEAD_S) ? -1 : 0); // 이웃 블럭 y 좌표
    int nbit = 1 << ((dir + 2) % 4); // 이웃 블럭 쪽 반대 방향 벽 비트

    if (Maze[y][x] & (bit << KNOWN_SHIFT)) return (Maze[y][x] & bit) != 0; // 현재 블럭에서 측정한 벽
    if (nx >= 0 && nx < MAZE_X && ny >= 0 && ny < MAZE_Y && (Maze[ny][nx] & (nbit << KNOWN_SHIFT))) return (Maze[ny][nx] & nbit) != 0; // 이웃 블럭에서 측정한 벽
    return Visited(x, y) || Visited(nx, ny); // 미측정 경계 (측정 블럭과 맞닿으면 벽 표시)
}

static void SendMap(void) // 저장 지도 UART 전송 함수 (측정 블럭 범위 그림, 16진 값)
{
    int x, y, d; // 지도 좌표, 방향 변수
    int minX = MAZE_X, maxX = -1, minY = MAZE_Y, maxY = -1; // 측정 블럭 범위
    int hex; // 블럭 벽 16진 값
    static const char HeadChar[4] = {'^', '>', 'v', '<'}; // 방향별 진행 방향 표시 문자

    for (y = 0; y < MAZE_Y; y++) // 전체 행 반복
    {
        for (x = 0; x < MAZE_X; x++) // 한 행 칸 반복
        {
            if (!(Maze[y][x] & VISIT)) continue; // 미측정 블럭 제외
            if (x < minX) minX = x; // 왼쪽 끝 갱신
            if (x > maxX) maxX = x; // 오른쪽 끝 갱신
            if (y < minY) minY = y; // 아래쪽 끝 갱신
            if (y > maxY) maxY = y; // 위쪽 끝 갱신
        }
    }
    if (maxX < 0) // 저장 지도 없음
    {
        UART1_SendString("\r\nNO MAP\r\n"); // 지도 없음 전송
        return; // 전송 종료
    }

    UART1_SendString("\r\nMAP (S:start M:mouse ^>v<:first move)\r\n"); // 지도 머리말, 표시 문자 설명 전송
    for (y = maxY; y >= minY; y--) // 위쪽 행부터 전송
    {
        for (x = minX; x <= maxX; x++) // 북쪽 벽 줄
        {
            UART1_Transmit('+'); // 칸 모서리
            SendChars(HasWall(x, y, WALL_N) ? '-' : ' ', 3); // 북쪽 벽 표시
        }
        UART1_SendString("+\r\n"); // 줄 끝 모서리
        for (x = minX; x <= maxX; x++) // 서쪽 벽과 칸 내용 줄
        {
            UART1_Transmit(HasWall(x, y, WALL_W) ? '|' : ' '); // 서쪽 벽 표시
            UART1_Transmit(' '); // 칸 여백
            if (x == current_x && y == current_y) UART1_Transmit('M'); // 현재 위치 표시
            else if (x == START_X && y == START_Y) UART1_Transmit('S'); // 출발점 표시
            else if (Maze[y][x] & PATH_SET) UART1_Transmit(HeadChar[(Maze[y][x] >> PATH_SHIFT) & 0x03]); // 처음 나간 진행 방향 표시
            else UART1_Transmit(' '); // 진행 방향 없는 블럭
            UART1_Transmit(' '); // 칸 여백
        }
        UART1_Transmit(HasWall(maxX, y, WALL_E) ? '|' : ' '); // 마지막 열 동쪽 벽 표시
        UART1_SendString("\r\n"); // 줄바꿈
    }
    for (x = minX; x <= maxX; x++) // 맨 아래 남쪽 벽 줄
    {
        UART1_Transmit('+'); // 칸 모서리
        SendChars(HasWall(x, minY, WALL_S) ? '-' : ' ', 3); // 남쪽 벽 표시
    }
    UART1_SendString("+\r\n"); // 줄 끝 모서리

    for (y = maxY; y >= minY; y--) // 칸별 16진 벽 값 전송 (위쪽 행부터)
    {
        for (x = minX; x <= maxX; x++) // 한 행 칸 반복
        {
            hex = 0; // 벽 값 초기화
            for (d = 0; d < 4; d++) if (HasWall(x, y, 1 << d)) hex |= (1 << d); // 그림과 같은 기준 벽 비트 계산
            UART1_Transmit(HexChar(hex)); // 벽 비트 16진 문자
            UART1_Transmit(' '); // 구분 공백
        }
        UART1_SendString("\r\n"); // 줄바꿈
    }
}

static void SaveMap(void) // 지도, 현재 위치 EEPROM 저장 함수 (측정 블럭 범위만 저장, 전원 차단 후 유지)
{
    int x, y; // 지도 좌표 변수
    int minX = MAZE_X, maxX = -1, minY = MAZE_Y, maxY = -1; // 측정 블럭 범위
    uint16_t addr = EE_MAP_ADDR + 8; // 지도 저장 주소

    for (y = 0; y < MAZE_Y; y++) // 전체 행 반복
    {
        for (x = 0; x < MAZE_X; x++) // 한 행 칸 반복
        {
            if (!(Maze[y][x] & VISIT)) continue; // 미측정 블럭 제외
            if (x < minX) minX = x; // 왼쪽 끝 갱신
            if (x > maxX) maxX = x; // 오른쪽 끝 갱신
            if (y < minY) minY = y; // 아래쪽 끝 갱신
            if (y > maxY) maxY = y; // 위쪽 끝 갱신
        }
    }
    if (maxX < 0) { minX = maxX = START_X; minY = maxY = START_Y; } // 측정 블럭 없으면 출발 블럭만 저장

    eeprom_update_byte((uint8_t *)(EE_MAP_ADDR + 1), (uint8_t)current_x); // 현재 x 좌표 저장
    eeprom_update_byte((uint8_t *)(EE_MAP_ADDR + 2), (uint8_t)current_y); // 현재 y 좌표 저장
    eeprom_update_byte((uint8_t *)(EE_MAP_ADDR + 3), (uint8_t)current_heading); // 현재 방향 저장
    eeprom_update_byte((uint8_t *)(EE_MAP_ADDR + 4), (uint8_t)minX); // 저장 범위 왼쪽 끝
    eeprom_update_byte((uint8_t *)(EE_MAP_ADDR + 5), (uint8_t)maxX); // 저장 범위 오른쪽 끝
    eeprom_update_byte((uint8_t *)(EE_MAP_ADDR + 6), (uint8_t)minY); // 저장 범위 아래쪽 끝
    eeprom_update_byte((uint8_t *)(EE_MAP_ADDR + 7), (uint8_t)maxY); // 저장 범위 위쪽 끝
    for (y = minY; y <= maxY; y++) // 저장 범위 행 반복
    {
        eeprom_update_block(&Maze[y][minX], (void *)addr, (maxX - minX + 1) * sizeof(Maze[0][0])); // 한 행 범위 저장
        addr += (maxX - minX + 1) * sizeof(Maze[0][0]); // 다음 행 주소
    }
    eeprom_update_byte((uint8_t *)EE_MAP_ADDR, EE_MAGIC); // 저장 완료 표시
}

static char LoadMap(void) // 지도, 현재 위치 EEPROM 읽기 함수 (저장값 없으면 FALSE)
{
    int x, y; // 지도 좌표 변수
    int minX, maxX, minY, maxY; // 저장 범위
    uint16_t addr = EE_MAP_ADDR + 8; // 지도 저장 주소

    if (eeprom_read_byte((uint8_t *)EE_MAP_ADDR) != EE_MAGIC) return FALSE; // 저장 지도 없음
    minX = eeprom_read_byte((uint8_t *)(EE_MAP_ADDR + 4)); // 저장 범위 왼쪽 끝
    maxX = eeprom_read_byte((uint8_t *)(EE_MAP_ADDR + 5)); // 저장 범위 오른쪽 끝
    minY = eeprom_read_byte((uint8_t *)(EE_MAP_ADDR + 6)); // 저장 범위 아래쪽 끝
    maxY = eeprom_read_byte((uint8_t *)(EE_MAP_ADDR + 7)); // 저장 범위 위쪽 끝
    if (maxX >= MAZE_X || maxY >= MAZE_Y || minX > maxX || minY > maxY) return FALSE; // 저장 범위 오류
    current_x = (int8_t)eeprom_read_byte((uint8_t *)(EE_MAP_ADDR + 1)); // 현재 x 좌표 읽기
    current_y = (int8_t)eeprom_read_byte((uint8_t *)(EE_MAP_ADDR + 2)); // 현재 y 좌표 읽기
    current_heading = eeprom_read_byte((uint8_t *)(EE_MAP_ADDR + 3)) & 0x03; // 현재 방향 읽기
    for (y = 0; y < MAZE_Y; y++) // 전체 행 반복
        for (x = 0; x < MAZE_X; x++) Maze[y][x] = 0; // 지도 초기화
    for (y = minY; y <= maxY; y++) // 저장 범위 행 반복
    {
        eeprom_read_block(&Maze[y][minX], (const void *)addr, (maxX - minX + 1) * sizeof(Maze[0][0])); // 한 행 범위 읽기
        addr += (maxX - minX + 1) * sizeof(Maze[0][0]); // 다음 행 주소
    }
    return TRUE; // 읽기 완료 반환
}

static int adjustmouse(void) // 벽 상태별 자세 보정 함수 (양쪽 벽 중앙 추종, 한쪽 벽 거리 유지, 벽 없으면 방향 유지)
{
    int adjLeftSensor, adjRightSensor; // 좌우 센서 평균값 변수
    int err, adj; // 치우침, 보정량 변수
    int diff; // 직진 시작 후 좌우 스텝 수 차이 (양수 시계 방향으로 틀어짐, 벽 없을 때 방향 유지용)
    uint8_t wallL, wallR, adjCase; // 좌우 벽 유무, 보정 방식 변수

    adjLeftSensor = ReadSensorAvg(LEFT_SENSOR); // 좌측 벽 거리 측정
    adjRightSensor = ReadSensorAvg(RIGHT_SENSOR); // 우측 벽 거리 측정
    wallL = (adjLeftSensor >= (int)(ref_leftSensor >> WALL_SHIFT)); // 좌측 벽 유무 판단
    wallR = (adjRightSensor >= (int)(ref_rightSensor >> WALL_SHIFT)); // 우측 벽 유무 판단
    diff = MotorGetDiff(); // 직진 중 틀어진 양 확인

    if (ReadSensorAvg(FRONT_SENSOR) > (StandardSensor[0] >> FRONT_ADJ_OFF_SHIFT)) // 정면 벽 아주 가까움 (정지 직전, 옆 센서에 정면 벽 반사 섞임)
    {
        prevCase = ADJ_NONE; // 보정 없음 저장
        prevErr = 0; // 직전 치우침 초기화
        MotorSetAdjust(0, 0); // 정면 벽 앞에서는 좌우 동일 속도 (정지 직전 잘못된 보정 방지)
        return 0; // 보정 미실시 반환
    }

    if (wallL && wallR) // 양쪽 벽 있음
    {
        adjCase = ADJ_BOTH; // 중앙 추종 설정
        err = (adjLeftSensor - (int)ref_leftSensor) - (adjRightSensor - (int)ref_rightSensor); // 중앙 대비 치우침 계산 (양수 좌측 치우침)
    }
    else if (wallL) // 좌측 벽만 있음
    {
        adjCase = ADJ_LEFT; // 좌측 벽 추종 설정
        err = adjLeftSensor - (int)ref_leftSensor; // 좌측 기준 거리 대비 치우침 계산
    }
    else if (wallR) // 우측 벽만 있음
    {
        adjCase = ADJ_RIGHT; // 우측 벽 추종 설정
        err = (int)ref_rightSensor - adjRightSensor; // 우측 기준 거리 대비 치우침 계산
    }
    else // 양쪽 벽 없음
    {
        prevCase = ADJ_NONE; // 보정 없음 저장
        prevErr = 0; // 직전 치우침 초기화
        adj = -diff * HOLD_K; // 틀어진 반대 방향으로 방향 유지 보정량 계산
        if (adj > ADJ_LIMIT) adj = ADJ_LIMIT; // 상한 제한
        if (adj < -ADJ_LIMIT) adj = -ADJ_LIMIT; // 하한 제한
        MotorSetAdjust(adj, -adj); // 시계 방향으로 틀어졌으면 왼쪽 감속, 오른쪽 가속
        return 0; // 벽 보정 미실시 반환
    }

    if (adjCase != prevCase) prevErr = err; // 보정 방식 변경 시 미분 보정량 튐 방지
    prevCase = adjCase; // 현재 보정 방식 저장
    adj = (err - prevErr) * ADJ_KD; // 치우침 변화 속도 비례 보정량 계산 (벽 쪽으로 다가가는 속도 억제)
    prevErr = err; // 직전 치우침 갱신
    if (err <= -ADJ_DEADBAND || err >= ADJ_DEADBAND) adj += err >> ADJ_KP_SHIFT; // 허용 범위 밖일 때 치우침 비례 보정량 추가
    if (adj > ADJ_LIMIT) adj = ADJ_LIMIT; // 상한 제한
    if (adj < -ADJ_LIMIT) adj = -ADJ_LIMIT; // 하한 제한

    MotorSetAdjust(adj, -adj); // 좌측 치우침 시 왼쪽 가속, 오른쪽 감속 (우측 치우침 시 반대)
    return 1; // 보정 실시 반환
}

static char WaitMsCheck(uint32_t ms) // 버튼 확인 ms 대기 함수 (버튼 입력 시 FALSE)
{
    uint32_t start = Millis(); // 대기 시작 시각 저장
    while ((Millis() - start) < ms) // 지정 시간 경과 대기
    {
        if (SW1() == TRUE || SW2() == TRUE) return FALSE; // 버튼 입력 시 중단 반환
    }
    return TRUE; // 대기 완료 반환
}

static char WaitMoveCheck(void) // 버튼 확인 동작 완료 대기 함수 (버튼 입력 시 FALSE)
{
    while (MotorIsBusy()) // 남은 스텝 존재 시 반복
    {
        if (SW1() == TRUE || SW2() == TRUE) // 버튼 입력 시
        {
            MotorPause(); // 즉시 정지
            return FALSE; // 중단 반환
        }
    }
    return TRUE; // 동작 완료 반환
}

static uint8_t ReadWallCenter(void) // 블럭 중앙 정지 상태 벽 유무 비트 반환 함수
{
    uint8_t wall = 0; // 벽 정보 초기화
    if (ReadSensorAvg(LEFT_SENSOR) > (ref_leftSensor >> JUDGE_SHIFT)) wall |= WALL_LEFT; // 좌측 벽 판단
    if (ReadSensorAvg(FRONT_SENSOR) > (StandardSensor[0] >> JUDGE_SHIFT)) wall |= WALL_FRONT; // 전방 벽 판단
    if (ReadSensorAvg(RIGHT_SENSOR) > (ref_rightSensor >> JUDGE_SHIFT)) wall |= WALL_RIGHT; // 우측 벽 판단
    return wall; // 벽 정보 반환
}

static void SavePath(int heading) // 현재 블럭 첫 진행 방향 저장 함수 (처음 나갈 때 방향만 저장)
{
    if (current_x < 0 || current_x >= MAZE_X || current_y < 0 || current_y >= MAZE_Y) return; // 지도 범위 밖 저장 방지
    if (Maze[current_y][current_x] & PATH_SET) return; // 이미 저장된 블럭 유지
    Maze[current_y][current_x] |= PATH_SET | (heading << PATH_SHIFT); // 진행 방향 저장
}

static uint16_t CenterAhead(uint16_t pos) // 현재 위치 앞쪽 가장 가까운 블럭 중앙 스텝 위치 반환 함수
{
    uint16_t n = 1; // 출발 블럭 기준 블럭 번호
    while (StepsForDistance(BLOCK_MM * n) <= pos) n++; // 현재 위치를 지난 블럭 중앙 제외
    return StepsForDistance(BLOCK_MM * n); // 블럭 중앙 스텝 위치 반환
}

static char RunToCenter(uint8_t side) // 측면 통로 블럭 중앙까지 연속 보정 직진 함수 (지나간 블럭 벽 저장, 버튼 입력 시 FALSE)
{
    uint32_t last; // 마지막 보정 시각
    uint16_t pos; // 출발점 기준 현재 스텝 위치
    uint16_t checkPos; // 다음 측면 벽 판단 스텝 위치
    uint16_t block = 0; // 지나온 블럭 경계 수
    unsigned int front; // 전방 센서값
    uint8_t openCnt = 0; // 측면 통로 연속 감지 횟수
    unsigned int sideRef; // 측면 통로 판단 기준값
    uint8_t frontCnt = 0; // 정면 벽 연속 감지 횟수
    char stopping = FALSE; // 블럭 중앙 정지 진행 여부
    char aligned = FALSE; // 정면 벽 거리 정지 실행 여부
    unsigned int frontSlow; // 정면 벽 정지 시작 기준값
    uint8_t passWall[PASS_MAX + 1]; // 지나간 블럭별 좌우 벽 정보 (블럭 경계에서 측정)
    uint16_t moved, k; // 이동 블럭 수, 저장 블럭 번호
    char ok = TRUE; // 정상 정지 여부

    for (k = 0; k <= PASS_MAX; k++) passWall[k] = PASS_NONE; // 벽 정보 미측정 초기화
    SavePath(current_heading); // 출발 블럭 진행 방향 저장
    prevErr = 0; // 직전 치우침 초기화
    prevCase = ADJ_NONE; // 직전 보정 방식 초기화
    checkPos = StepsForDistance(LOOK_MM); // 첫 블럭 경계 판단 위치 설정
    frontSlow = StandardSensor[0] - (StandardSensor[0] >> FRONT_SLOW_SHIFT); // 전방 기준값보다 작은 정지 시작 기준값 설정
    sideRef = (side == LEFT_SENSOR) ? (ref_leftSensor >> JUDGE_SHIFT) : (ref_rightSensor >> JUDGE_SHIFT); // 감지 측면 기준값 설정
    MotorRunForward(); // 가속 후 연속 직진 시작
    last = Millis(); // 보정 시각 초기화

    while (MotorIsBusy()) // 정지 완료까지 반복
    {
        if (SW1() == TRUE || SW2() == TRUE) // 버튼 입력 시
        {
            MotorPause(); // 즉시 정지
            ok = FALSE; // 중단 저장
            break; // 지나간 블럭 저장 후 중단
        }
        if ((Millis() - last) < ADJ_PERIOD_MS) continue; // 보정 주기 대기
        last = Millis(); // 보정 시각 갱신
        pos = MotorGetSteps(); // 현재 스텝 위치 확인
        front = ReadSensorAvg(FRONT_SENSOR); // 전방 센서값 측정

        if (!stopping) // 연속 직진 중
        {
            if (front > (StandardSensor[0] >> FRONT_DETECT_SHIFT)) frontCnt++; // 정면 벽 감지 횟수 증가
            else frontCnt = 0; // 감지 횟수 초기화
            if (frontCnt >= FRONT_STOP_CNT) // 앞 블럭 정면 벽 감지
            {
                MotorStopAt(CenterAhead(pos)); // 앞 블럭 중앙에서 정지
                stopping = TRUE; // 정지 진행 설정
            }
            else if (pos >= checkPos) // 블럭 경계 판단 위치 도달
            {
                if (ReadSensorAvg(side) < sideRef) // 측면 통로 감지
                {
                    if (++openCnt >= SIDE_OPEN_CNT) // 측면 통로 연속 감지
                    {
                        MotorStopAt(CenterAhead(pos)); // 측면 통로 블럭 중앙에서 정지
                        stopping = TRUE; // 정지 진행 설정
                    }
                }
                else // 측면 벽 있음
                {
                    openCnt = 0; // 감지 횟수 초기화
                    block++; // 다음 블럭으로 판단 위치 이동
                    if (block <= PASS_MAX) // 저장 범위 안
                    {
                        passWall[block] = (side == LEFT_SENSOR) ? WALL_LEFT : WALL_RIGHT; // 판단 측면 벽 저장
                        if (side == LEFT_SENSOR && ReadSensorAvg(RIGHT_SENSOR) > (ref_rightSensor >> JUDGE_SHIFT)) passWall[block] |= WALL_RIGHT; // 반대쪽 우측 벽 저장
                        if (side == RIGHT_SENSOR && ReadSensorAvg(LEFT_SENSOR) > (ref_leftSensor >> JUDGE_SHIFT)) passWall[block] |= WALL_LEFT; // 반대쪽 좌측 벽 저장
                    }
                    checkPos = StepsForDistance(LOOK_MM + BLOCK_MM * block); // 다음 블럭 경계 판단 위치 설정
                }
            }
        }
        else if (!aligned && front > frontSlow) // 정지 중 정면 벽 정지 시작 기준 도달
        {
            MotorStopIn(FRONT_STOP_STEPS); // 전방 기준 거리 부근에서 정지 (거리 오차 보정)
            aligned = TRUE; // 정면 벽 정지 실행 저장
        }

        adjustmouse(); // 자세 보정 (감속 시작 후에는 무시)
    }

    moved = (MotorGetSteps() + StepsForDistance(BLOCK_MM >> 1)) / StepsForDistance(BLOCK_MM); // 이동 블럭 수 반올림 계산
    for (k = 1; k <= moved; k++) // 지나간 블럭 순서대로
    {
        Update_position(current_heading); // 1블럭 좌표 갱신
        if (k < moved) SavePath(current_heading); // 통과한 블럭 진행 방향 저장
        if (k < moved && k <= PASS_MAX && passWall[k] != PASS_NONE) // 통과한 블럭 (정지 블럭은 중앙에서 다시 측정)
            Save_map(0, (passWall[k] & WALL_LEFT) != 0, (passWall[k] & WALL_RIGHT) != 0, current_heading); // 전방 열림, 좌우 벽 저장
    }
    return ok; // 정상 정지 여부 반환
}

static char CalReady(void) // Mode 3 보정값 확인 함수 (보정값 없으면 FALSE)
{
    if (StandardSensor[0] == 0 || ref_leftSensor == 0 || ref_rightSensor == 0) // Mode 3 보정값 없음
    {
        LED_ON(LED_ALL); // 보정 필요 표시
        WaitMs(CAL_HOLD_MS); // 표시 유지
        return FALSE; // 주행 취소 반환
    }
    return TRUE; // 주행 가능 반환
}

static void ModeLeftHand(void) // Mode 4 좌수법 지도 저장 주행 함수 (연속 직진)
{
    uint8_t wall; // 블럭 중앙 벽 정보

    if (!CalReady()) return; // 보정값 없으면 주행 취소

    WaitMs(START_DELAY_MS); // 출발 전 대기
    ClearSwitch(); // 출발 전 입력 제거
    LED_OFF(LED_ALL); // 주행 상태 표시 초기화
    ResetMap(); // 출발점 북쪽 기준 지도 초기화

    while (1) // 버튼 입력 전까지 탐색 반복
    {
        wall = ReadWallCenter(); // 블럭 중앙 벽 정보 측정
        SaveCenter(wall); // 현재 블럭 벽 정보 지도 저장

        if (!(wall & WALL_LEFT)) // 좌측 벽 없음
        {
            LED_ON(LED3); // 좌회전 표시
            LED_OFF(LED4); // 우회전 표시 소등
            MotorTurnCCWSteps(StepsForTurn(TURN_DEG) + TURN_CCW_EXTRA); // 제자리 좌회전 90도 (추가 스텝 반영)
            Update_heading('L'); // 방향 좌회전 갱신
        }
        else if (wall & WALL_FRONT) // 좌측 벽 있음, 전방 벽 있음
        {
            if (!(wall & WALL_RIGHT)) // 우측 벽 없음
            {
                LED_OFF(LED3); // 좌회전 표시 소등
                LED_ON(LED4); // 우회전 표시
                MotorTurnCWSteps(StepsForTurn(TURN_DEG) + TURN_CW_EXTRA); // 제자리 우회전 90도 (추가 스텝 반영)
                Update_heading('R'); // 방향 우회전 갱신
            }
            else // 좌측, 전방, 우측 모두 막힘
            {
                LED_ON(LED3); // 180도 회전 표시
                LED_ON(LED4); // 180도 회전 표시
                MotorTurnCCWSteps(TURN_180_STEPS); // 제자리 180도 회전
                Update_heading('B'); // 방향 반대 갱신
            }
        }
        else // 좌측 벽 있음, 전방 열림
        {
            LED_OFF(LED3); // 직진 표시
            LED_OFF(LED4); // 회전 표시 소등
        }

        if (MotorIsBusy()) // 회전 동작 실행 중
        {
            if (!WaitMoveCheck()) break; // 회전 완료 대기
            if (!WaitMsCheck(TURN_WAIT_MS)) break; // 회전 후 대기
        }
        LED_OFF(LED3); // 표시 소등
        LED_OFF(LED4); // 표시 소등

        if (!RunToCenter(LEFT_SENSOR)) break; // 좌측 통로 블럭 중앙까지 연속 보정 직진 (지나간 블럭 저장)
        if (!WaitMsCheck(STOP_WAIT_MS)) break; // 벽 판단 전 대기
    }
    LED_ON(LED_ALL); // 지도 저장 중 표시
    SaveMap(); // 지도 EEPROM 저장
    WaitMs(SAVE_HOLD_MS); // 저장 완료 표시 유지
    LED_OFF(LED_ALL); // 저장 완료 소등
    SendMap(); // 버튼으로 주행 종료 후 지도 전송
}

static uint8_t Dist[MAZE_Y][MAZE_X]; // 목표 기준 칸별 거리 저장 배열
static int goal_x, goal_y; // 목표 블럭 좌표
static char strictEdge = TRUE; // 경계 판단 방식 (TRUE 양쪽 측정 모두 열림, FALSE 한쪽만 열림)

static int StepX(int dir) // 방향별 x 좌표 변화량 반환 함수
{
    return (dir == HEAD_E) ? 1 : (dir == HEAD_W) ? -1 : 0; // 동쪽 1, 서쪽 -1
}

static int StepY(int dir) // 방향별 y 좌표 변화량 반환 함수
{
    return (dir == HEAD_N) ? 1 : (dir == HEAD_S) ? -1 : 0; // 북쪽 1, 남쪽 -1
}

static int Known(int x, int y) // 경로 사용 가능 블럭 여부 반환 함수 (측정 블럭 또는 목표 블럭)
{
    return Visited(x, y) || (x == goal_x && y == goal_y); // 목표 블럭은 미측정이어도 사용 (버튼 정지로 벽 측정 전 종료)
}

static int CanMove(int x, int y, int dir) // 지도상 이동 가능 여부 반환 함수 (측정 블럭 사이 열린 경계만 이동)
{
    int nx = x + StepX(dir), ny = y + StepY(dir); // 이웃 블럭 좌표
    int openA, openB; // 현재 블럭 쪽, 이웃 블럭 쪽 열림 여부

    if (!Known(x, y) || !Known(nx, ny)) return 0; // 미측정 블럭 이동 제외
    openA = !HasWall(x, y, 1 << dir); // 현재 블럭 쪽 경계 열림
    openB = !HasWall(nx, ny, 1 << ((dir + 2) % 4)); // 이웃 블럭 쪽 경계 열림
    return strictEdge ? (openA && openB) : (openA || openB); // 엄격 모드는 양쪽 모두 열림일 때만 이동
}

static char MakeDist(void) // 목표 블럭부터 칸별 거리 채우기 함수 (BFS, 대기열 넘침 시 FALSE)
{
    static uint16_t queue[QUEUE_N]; // 거리 계산 대기 블럭 번호 저장 배열 (원형 대기열)
    uint8_t head = 0, tail = 0; // 대기열 읽기, 쓰기 위치 (끝 다음 처음으로 순환)
    int x, y, d, nx, ny; // 현재 좌표, 방향, 이웃 좌표 변수

    for (y = 0; y < MAZE_Y; y++) // 전체 행 반복
        for (x = 0; x < MAZE_X; x++) Dist[y][x] = DIST_NONE; // 전체 칸 거리 미계산 초기화
    Dist[goal_y][goal_x] = 0; // 목표 블럭 거리 0
    queue[tail] = goal_y * MAZE_X + goal_x; // 목표 블럭 대기열 추가
    tail = (tail + 1) & (QUEUE_N - 1); // 쓰기 위치 순환

    while (head != tail) // 대기 블럭 남아 있을 때 반복
    {
        x = queue[head] % MAZE_X; // 블럭 번호 x 좌표 변환
        y = queue[head] / MAZE_X; // 블럭 번호 y 좌표 변환
        head = (head + 1) & (QUEUE_N - 1); // 다음 대기 블럭
        if (Dist[y][x] >= DIST_NONE - 1) continue; // 거리 상한 도달 블럭 확장 제외
        for (d = 0; d < 4; d++) // 4방향 이웃 확인
        {
            if (!CanMove(x, y, d)) continue; // 벽 또는 미측정 블럭 제외
            nx = x + StepX(d); // 이웃 x 좌표
            ny = y + StepY(d); // 이웃 y 좌표
            if (Dist[ny][nx] != DIST_NONE) continue; // 이미 계산한 블럭 제외
            if (((tail + 1) & (QUEUE_N - 1)) == head) return FALSE; // 대기열 넘침
            Dist[ny][nx] = Dist[y][x] + 1; // 현재 거리 + 1 저장
            queue[tail] = ny * MAZE_X + nx; // 이웃 블럭 대기열 추가
            tail = (tail + 1) & (QUEUE_N - 1); // 쓰기 위치 순환
        }
    }
    return TRUE; // 거리 계산 완료 반환
}

static int NextDir(int x, int y, int heading) // 거리가 1 작은 이웃 방향 반환 함수 (직진 우선, 없으면 -1)
{
    int k, d; // 탐색 순서, 방향 변수
    for (k = 0; k < 4; k++) // 직진, 우, 후, 좌 순서 확인
    {
        d = (heading + k) % 4; // 확인 방향
        if (CanMove(x, y, d) && Dist[y + StepY(d)][x + StepX(d)] == Dist[y][x] - 1) return d; // 목표에 1칸 가까운 방향 반환
    }
    return -1; // 진행 방향 없음
}

static char TurnTo(int dir) // 지정 방향 제자리 회전 함수 (버튼 입력 시 FALSE)
{
    int rel = (dir - current_heading + 4) % 4; // 현재 방향 기준 회전량 (0 직진, 1 우, 2 후, 3 좌)

    if (rel == 0) return TRUE; // 회전 없음
    if (rel == 1) // 우회전
    {
        MotorTurnCWSteps(StepsForTurn(TURN_DEG) + TURN_CW_EXTRA); // 제자리 우회전 90도 (추가 스텝 반영)
        Update_heading('R'); // 방향 우회전 갱신
    }
    else if (rel == 3) // 좌회전
    {
        MotorTurnCCWSteps(StepsForTurn(TURN_DEG) + TURN_CCW_EXTRA); // 제자리 좌회전 90도 (추가 스텝 반영)
        Update_heading('L'); // 방향 좌회전 갱신
    }
    else // 180도 회전
    {
        MotorTurnCCWSteps(TURN_180_STEPS); // 제자리 180도 회전
        Update_heading('B'); // 방향 반대 갱신
    }
    if (!WaitMoveCheck()) return FALSE; // 회전 완료 대기
    if (!WaitMsCheck(TURN_WAIT_MS)) return FALSE; // 회전 후 대기
    return TRUE; // 회전 완료 반환
}

static char RunBlocks(uint16_t n, char wallAhead) // n블럭 연속 보정 직진 함수 (한 번 가속, 정속, 감속, 실제 이동 블럭만 좌표 갱신, 버튼 입력 시 FALSE)
{
    uint32_t last; // 마지막 보정 시각
    uint16_t pos; // 출발점 기준 현재 스텝 위치
    uint16_t goal; // 정지 목표 스텝 위치
    unsigned int frontSlow; // 정면 벽 정지 시작 기준값
    char aligned = FALSE; // 정면 벽 거리 정지 실행 여부
    char ok = TRUE; // 정상 도착 여부
    uint16_t moved, k; // 이동 블럭 수, 좌표 갱신 반복 변수

    frontSlow = StandardSensor[0] - (StandardSensor[0] >> FRONT_SLOW_SHIFT); // 전방 기준값의 3/4 설정
    prevErr = 0; // 직전 치우침 초기화
    prevCase = ADJ_NONE; // 직전 보정 방식 초기화
    goal = StepsForDistance(BLOCK_MM * n); // n블럭 뒤 블럭 중앙 스텝 위치
    MotorRunForward(); // 가속 후 연속 직진 시작
    MotorStopAt(goal); // n블럭 뒤 블럭 중앙에서 감속 정지 설정
    last = Millis(); // 보정 시각 초기화

    while (MotorIsBusy()) // 정지 완료까지 반복
    {
        if (SW1() == TRUE || SW2() == TRUE) // 버튼 입력 시
        {
            MotorPause(); // 즉시 정지
            ok = FALSE; // 중단 저장
            break; // 이동 블럭 좌표 갱신 후 중단
        }
        if ((Millis() - last) < ADJ_PERIOD_MS) continue; // 보정 주기 대기
        last = Millis(); // 보정 시각 갱신
        pos = MotorGetSteps(); // 현재 스텝 위치 확인
        if (wallAhead && !aligned && pos + StepsForDistance(BLOCK_MM >> 1) >= goal && ReadSensorAvg(FRONT_SENSOR) > frontSlow) // 끝 블럭 반 블럭 이내에서 정면 벽 정지 시작 기준 도달 (지도상 정면 벽 있을 때만)
        {
            MotorStopIn(FRONT_STOP_STEPS); // 전방 기준 거리 부근에서 정지 (거리 오차 보정)
            aligned = TRUE; // 정면 벽 정지 실행 저장
        }
        adjustmouse(); // 자세 보정 (감속 시작 후에는 무시)
    }
    moved = (MotorGetSteps() + StepsForDistance(BLOCK_MM >> 1)) / StepsForDistance(BLOCK_MM); // 이동 블럭 수 반올림 계산 (실제 이동 거리 기준)
    for (k = 0; k < moved; k++) Update_position(current_heading); // 실제 이동 블럭 수만큼 좌표 갱신
    return ok; // 정상 도착 여부 반환
}

static void ModeShortest(void) // Mode 6 저장 지도 기반 최단거리 주행 함수
{
    int dir, x, y; // 진행 방향, 직진 끝 좌표 변수
    uint16_t n; // 연속 직진 블럭 수
    char ok; // 거리 계산 성공 여부

    if (!CalReady()) return; // 보정값 없으면 주행 취소
    if (!LoadMap()) // EEPROM 저장 지도 없음
    {
        UART1_SendString("\r\nNO MAP\r\n"); // 지도 없음 전송
        LED_ON(LED_ALL); // 지도 없음 표시
        WaitMs(CAL_HOLD_MS); // 표시 유지
        return; // 주행 취소
    }
    goal_x = current_x; // Mode 4 종료 블럭 목표 x 좌표
    goal_y = current_y; // Mode 4 종료 블럭 목표 y 좌표
    if (goal_x < 0 || goal_x >= MAZE_X || goal_y < 0 || goal_y >= MAZE_Y) // 목표 좌표가 지도 범위 밖 (Mode 4 위치 오차)
    {
        LED_ON(LED_ALL); // 주행 불가 표시
        WaitMs(CAL_HOLD_MS); // 표시 유지
        return; // 주행 취소 (지도 밖 메모리 쓰기 방지)
    }
    strictEdge = TRUE; // 양쪽 측정 모두 열린 경계만 사용
    ok = MakeDist(); // 목표 기준 칸별 거리 계산
    if (ok && Dist[START_Y][START_X] == DIST_NONE) // 엄격 모드 경로 없음 (벽 측정값 서로 다름)
    {
        strictEdge = FALSE; // 한쪽만 열린 경계도 사용
        ok = MakeDist(); // 거리 다시 계산
    }
    if (!ok || Dist[START_Y][START_X] == DIST_NONE || Dist[START_Y][START_X] == 0) // 계산 실패, 경로 없음 또는 출발점이 목표
    {
        LED_ON(LED_ALL); // 주행 불가 표시
        WaitMs(CAL_HOLD_MS); // 표시 유지
        return; // 주행 취소
    }

    current_x = START_X; // 출발점 x 좌표
    current_y = START_Y; // 출발점 y 좌표
    current_heading = HEAD_N; // 출발 방향 북쪽 (Mode 4 출발 방향과 동일하게 놓기)
    WaitMs(START_DELAY_MS); // 출발 전 대기
    ClearSwitch(); // 출발 전 입력 제거
    LED_OFF(LED_ALL); // 주행 상태 표시 초기화

    while (current_x >= 0 && current_x < MAZE_X && current_y >= 0 && current_y < MAZE_Y && Dist[current_y][current_x] != 0) // 지도 범위 안에서 목표 블럭 도착 전까지 반복 (위치 오차로 지도 밖이면 중단)
    {
        dir = NextDir(current_x, current_y, current_heading); // 다음 진행 방향 선택
        if (dir < 0) break; // 진행 방향 없음
        n = 1; // 연속 직진 블럭 수 초기화
        x = current_x + StepX(dir); // 1블럭 앞 x 좌표
        y = current_y + StepY(dir); // 1블럭 앞 y 좌표
        while (NextDir(x, y, dir) == dir) // 같은 방향 최단 경로 이어지는 동안
        {
            x += StepX(dir); // 다음 블럭 x 좌표
            y += StepY(dir); // 다음 블럭 y 좌표
            n++; // 연속 직진 블럭 수 증가
        }
        if (!TurnTo(dir)) break; // 진행 방향 회전
        if (!RunBlocks(n, HasWall(x, y, 1 << dir))) break; // n블럭 연속 직진 (정지 블럭 앞 벽 여부 전달)
        if (!WaitMsCheck(STOP_WAIT_MS)) break; // 정지 후 대기
    }
    LED_ON(LED_ALL); // 주행 종료 표시
    WaitMs(SAVE_HOLD_MS); // 표시 유지
    LED_OFF(LED_ALL); // 표시 소등
    LoadMap(); // 저장 위치 복구 (Mode 5 전송, Mode 6 재실행용)
}

int main(void) // 초기화 및 모드 선택 실행 함수
{
    unsigned char mode = MODE_MOTOR; // 현재 모드 번호 (0 ~ 5)

    InitializeSysTick(); // 1ms 시간 측정 초기화
    InitializeSwitch(); // 스위치 외부 인터럽트 초기화
    InitializeStepMotor(); // 모터 포트, 타이머, 가속 테이블 초기화
    InitializeSensor(); // 센서 및 ADC 초기화
    InitializeLED(); // LED 초기화
    UART1_Init(); // UART1 9600bps 초기화

    LoadMap(); // 저장 지도 읽기 (Mode 5 전송용)
    LoadCal(); // 저장 보정값 읽기 (없으면 Mode 3 필요)
    sei(); // 전역 인터럽트 허용
    MotorRelease(); // 대기 중 코일 전류 차단 (발열 감소)
    ShowMode(mode); // 시작 모드 표시

    while (1) // 모드 선택 반복
    {
        if (SW1() == TRUE) // 버튼 A 모드 변경
        {
            mode++; // 다음 모드
            mode %= MODE_NUM; // 0 ~ 5 순환
            ShowMode(mode); // 현재 모드 표시
        }
        if (SW2() == TRUE) // 버튼 B 모드 실행
        {
            switch (mode) // 선택 모드 실행
            {
            case MODE_MOTOR: ModeMotorTest(); break; // Mode 1 실행
            case MODE_SENSOR: ModeSensorTest(); break; // Mode 2 실행
            case MODE_CAL: ModeCalibration(); break; // Mode 3 실행
            case MODE_MAP: ModeLeftHand(); break; // Mode 4 실행
            case MODE_SEND: SendMap(); break; // Mode 5 실행 (저장 지도 전송)
            case MODE_SHORT: ModeShortest(); break; // Mode 6 실행 (최단거리 주행)
            }
            ClearSwitch(); // 실행 중 남은 입력 제거
            MotorRelease(); // 모드 실행 후 대기 중 코일 전류 차단 (발열 감소)
            ShowMode(mode); // 현재 모드 표시 복귀
        }
    }
    return 0; // 정상 종료 반환
}
