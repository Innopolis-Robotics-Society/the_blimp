#pragma once
// MESSAGE BLIMP_UWB_STATUS PACKING

#define MAVLINK_MSG_ID_BLIMP_UWB_STATUS 14000


typedef struct __mavlink_blimp_uwb_status_t {
 uint64_t time_usec; /*< [us] Timestamp on the bridge.*/
 float x_m; /*< [m] X in local hall frame.*/
 float y_m; /*< [m] Y in local hall frame.*/
 float z_m; /*< [m] Z in local hall frame.*/
 uint16_t age_ms; /*< [ms] Data age at send time.*/
 uint8_t quality; /*< [%] Fix quality, 0..100.*/
 uint8_t valid; /*<  1 if fix is valid.*/
} mavlink_blimp_uwb_status_t;

#define MAVLINK_MSG_ID_BLIMP_UWB_STATUS_LEN 24
#define MAVLINK_MSG_ID_BLIMP_UWB_STATUS_MIN_LEN 24
#define MAVLINK_MSG_ID_14000_LEN 24
#define MAVLINK_MSG_ID_14000_MIN_LEN 24

#define MAVLINK_MSG_ID_BLIMP_UWB_STATUS_CRC 230
#define MAVLINK_MSG_ID_14000_CRC 230



#if MAVLINK_COMMAND_24BIT
#define MAVLINK_MESSAGE_INFO_BLIMP_UWB_STATUS { \
    14000, \
    "BLIMP_UWB_STATUS", \
    7, \
    {  { "time_usec", NULL, MAVLINK_TYPE_UINT64_T, 0, 0, offsetof(mavlink_blimp_uwb_status_t, time_usec) }, \
         { "x_m", NULL, MAVLINK_TYPE_FLOAT, 0, 8, offsetof(mavlink_blimp_uwb_status_t, x_m) }, \
         { "y_m", NULL, MAVLINK_TYPE_FLOAT, 0, 12, offsetof(mavlink_blimp_uwb_status_t, y_m) }, \
         { "z_m", NULL, MAVLINK_TYPE_FLOAT, 0, 16, offsetof(mavlink_blimp_uwb_status_t, z_m) }, \
         { "age_ms", NULL, MAVLINK_TYPE_UINT16_T, 0, 20, offsetof(mavlink_blimp_uwb_status_t, age_ms) }, \
         { "quality", NULL, MAVLINK_TYPE_UINT8_T, 0, 22, offsetof(mavlink_blimp_uwb_status_t, quality) }, \
         { "valid", NULL, MAVLINK_TYPE_UINT8_T, 0, 23, offsetof(mavlink_blimp_uwb_status_t, valid) }, \
         } \
}
#else
#define MAVLINK_MESSAGE_INFO_BLIMP_UWB_STATUS { \
    "BLIMP_UWB_STATUS", \
    7, \
    {  { "time_usec", NULL, MAVLINK_TYPE_UINT64_T, 0, 0, offsetof(mavlink_blimp_uwb_status_t, time_usec) }, \
         { "x_m", NULL, MAVLINK_TYPE_FLOAT, 0, 8, offsetof(mavlink_blimp_uwb_status_t, x_m) }, \
         { "y_m", NULL, MAVLINK_TYPE_FLOAT, 0, 12, offsetof(mavlink_blimp_uwb_status_t, y_m) }, \
         { "z_m", NULL, MAVLINK_TYPE_FLOAT, 0, 16, offsetof(mavlink_blimp_uwb_status_t, z_m) }, \
         { "age_ms", NULL, MAVLINK_TYPE_UINT16_T, 0, 20, offsetof(mavlink_blimp_uwb_status_t, age_ms) }, \
         { "quality", NULL, MAVLINK_TYPE_UINT8_T, 0, 22, offsetof(mavlink_blimp_uwb_status_t, quality) }, \
         { "valid", NULL, MAVLINK_TYPE_UINT8_T, 0, 23, offsetof(mavlink_blimp_uwb_status_t, valid) }, \
         } \
}
#endif

/**
 * @brief Pack a blimp_uwb_status message
 * @param system_id ID of this system
 * @param component_id ID of this component (e.g. 200 for IMU)
 * @param msg The MAVLink message to compress the data into
 *
 * @param time_usec [us] Timestamp on the bridge.
 * @param x_m [m] X in local hall frame.
 * @param y_m [m] Y in local hall frame.
 * @param z_m [m] Z in local hall frame.
 * @param age_ms [ms] Data age at send time.
 * @param quality [%] Fix quality, 0..100.
 * @param valid  1 if fix is valid.
 * @return length of the message in bytes (excluding serial stream start sign)
 */
static inline uint16_t mavlink_msg_blimp_uwb_status_pack(uint8_t system_id, uint8_t component_id, mavlink_message_t* msg,
                               uint64_t time_usec, float x_m, float y_m, float z_m, uint16_t age_ms, uint8_t quality, uint8_t valid)
{
#if MAVLINK_NEED_BYTE_SWAP || !MAVLINK_ALIGNED_FIELDS
    char buf[MAVLINK_MSG_ID_BLIMP_UWB_STATUS_LEN];
    _mav_put_uint64_t(buf, 0, time_usec);
    _mav_put_float(buf, 8, x_m);
    _mav_put_float(buf, 12, y_m);
    _mav_put_float(buf, 16, z_m);
    _mav_put_uint16_t(buf, 20, age_ms);
    _mav_put_uint8_t(buf, 22, quality);
    _mav_put_uint8_t(buf, 23, valid);

        memcpy(_MAV_PAYLOAD_NON_CONST(msg), buf, MAVLINK_MSG_ID_BLIMP_UWB_STATUS_LEN);
#else
    mavlink_blimp_uwb_status_t packet;
    packet.time_usec = time_usec;
    packet.x_m = x_m;
    packet.y_m = y_m;
    packet.z_m = z_m;
    packet.age_ms = age_ms;
    packet.quality = quality;
    packet.valid = valid;

        memcpy(_MAV_PAYLOAD_NON_CONST(msg), &packet, MAVLINK_MSG_ID_BLIMP_UWB_STATUS_LEN);
#endif

    msg->msgid = MAVLINK_MSG_ID_BLIMP_UWB_STATUS;
    return mavlink_finalize_message(msg, system_id, component_id, MAVLINK_MSG_ID_BLIMP_UWB_STATUS_MIN_LEN, MAVLINK_MSG_ID_BLIMP_UWB_STATUS_LEN, MAVLINK_MSG_ID_BLIMP_UWB_STATUS_CRC);
}

/**
 * @brief Pack a blimp_uwb_status message
 * @param system_id ID of this system
 * @param component_id ID of this component (e.g. 200 for IMU)
 * @param status MAVLink status structure
 * @param msg The MAVLink message to compress the data into
 *
 * @param time_usec [us] Timestamp on the bridge.
 * @param x_m [m] X in local hall frame.
 * @param y_m [m] Y in local hall frame.
 * @param z_m [m] Z in local hall frame.
 * @param age_ms [ms] Data age at send time.
 * @param quality [%] Fix quality, 0..100.
 * @param valid  1 if fix is valid.
 * @return length of the message in bytes (excluding serial stream start sign)
 */
static inline uint16_t mavlink_msg_blimp_uwb_status_pack_status(uint8_t system_id, uint8_t component_id, mavlink_status_t *_status, mavlink_message_t* msg,
                               uint64_t time_usec, float x_m, float y_m, float z_m, uint16_t age_ms, uint8_t quality, uint8_t valid)
{
#if MAVLINK_NEED_BYTE_SWAP || !MAVLINK_ALIGNED_FIELDS
    char buf[MAVLINK_MSG_ID_BLIMP_UWB_STATUS_LEN];
    _mav_put_uint64_t(buf, 0, time_usec);
    _mav_put_float(buf, 8, x_m);
    _mav_put_float(buf, 12, y_m);
    _mav_put_float(buf, 16, z_m);
    _mav_put_uint16_t(buf, 20, age_ms);
    _mav_put_uint8_t(buf, 22, quality);
    _mav_put_uint8_t(buf, 23, valid);

        memcpy(_MAV_PAYLOAD_NON_CONST(msg), buf, MAVLINK_MSG_ID_BLIMP_UWB_STATUS_LEN);
#else
    mavlink_blimp_uwb_status_t packet;
    packet.time_usec = time_usec;
    packet.x_m = x_m;
    packet.y_m = y_m;
    packet.z_m = z_m;
    packet.age_ms = age_ms;
    packet.quality = quality;
    packet.valid = valid;

        memcpy(_MAV_PAYLOAD_NON_CONST(msg), &packet, MAVLINK_MSG_ID_BLIMP_UWB_STATUS_LEN);
#endif

    msg->msgid = MAVLINK_MSG_ID_BLIMP_UWB_STATUS;
#if MAVLINK_CRC_EXTRA
    return mavlink_finalize_message_buffer(msg, system_id, component_id, _status, MAVLINK_MSG_ID_BLIMP_UWB_STATUS_MIN_LEN, MAVLINK_MSG_ID_BLIMP_UWB_STATUS_LEN, MAVLINK_MSG_ID_BLIMP_UWB_STATUS_CRC);
#else
    return mavlink_finalize_message_buffer(msg, system_id, component_id, _status, MAVLINK_MSG_ID_BLIMP_UWB_STATUS_MIN_LEN, MAVLINK_MSG_ID_BLIMP_UWB_STATUS_LEN);
#endif
}

/**
 * @brief Pack a blimp_uwb_status message on a channel
 * @param system_id ID of this system
 * @param component_id ID of this component (e.g. 200 for IMU)
 * @param chan The MAVLink channel this message will be sent over
 * @param msg The MAVLink message to compress the data into
 * @param time_usec [us] Timestamp on the bridge.
 * @param x_m [m] X in local hall frame.
 * @param y_m [m] Y in local hall frame.
 * @param z_m [m] Z in local hall frame.
 * @param age_ms [ms] Data age at send time.
 * @param quality [%] Fix quality, 0..100.
 * @param valid  1 if fix is valid.
 * @return length of the message in bytes (excluding serial stream start sign)
 */
static inline uint16_t mavlink_msg_blimp_uwb_status_pack_chan(uint8_t system_id, uint8_t component_id, uint8_t chan,
                               mavlink_message_t* msg,
                                   uint64_t time_usec,float x_m,float y_m,float z_m,uint16_t age_ms,uint8_t quality,uint8_t valid)
{
#if MAVLINK_NEED_BYTE_SWAP || !MAVLINK_ALIGNED_FIELDS
    char buf[MAVLINK_MSG_ID_BLIMP_UWB_STATUS_LEN];
    _mav_put_uint64_t(buf, 0, time_usec);
    _mav_put_float(buf, 8, x_m);
    _mav_put_float(buf, 12, y_m);
    _mav_put_float(buf, 16, z_m);
    _mav_put_uint16_t(buf, 20, age_ms);
    _mav_put_uint8_t(buf, 22, quality);
    _mav_put_uint8_t(buf, 23, valid);

        memcpy(_MAV_PAYLOAD_NON_CONST(msg), buf, MAVLINK_MSG_ID_BLIMP_UWB_STATUS_LEN);
#else
    mavlink_blimp_uwb_status_t packet;
    packet.time_usec = time_usec;
    packet.x_m = x_m;
    packet.y_m = y_m;
    packet.z_m = z_m;
    packet.age_ms = age_ms;
    packet.quality = quality;
    packet.valid = valid;

        memcpy(_MAV_PAYLOAD_NON_CONST(msg), &packet, MAVLINK_MSG_ID_BLIMP_UWB_STATUS_LEN);
#endif

    msg->msgid = MAVLINK_MSG_ID_BLIMP_UWB_STATUS;
    return mavlink_finalize_message_chan(msg, system_id, component_id, chan, MAVLINK_MSG_ID_BLIMP_UWB_STATUS_MIN_LEN, MAVLINK_MSG_ID_BLIMP_UWB_STATUS_LEN, MAVLINK_MSG_ID_BLIMP_UWB_STATUS_CRC);
}

/**
 * @brief Encode a blimp_uwb_status struct
 *
 * @param system_id ID of this system
 * @param component_id ID of this component (e.g. 200 for IMU)
 * @param msg The MAVLink message to compress the data into
 * @param blimp_uwb_status C-struct to read the message contents from
 */
static inline uint16_t mavlink_msg_blimp_uwb_status_encode(uint8_t system_id, uint8_t component_id, mavlink_message_t* msg, const mavlink_blimp_uwb_status_t* blimp_uwb_status)
{
    return mavlink_msg_blimp_uwb_status_pack(system_id, component_id, msg, blimp_uwb_status->time_usec, blimp_uwb_status->x_m, blimp_uwb_status->y_m, blimp_uwb_status->z_m, blimp_uwb_status->age_ms, blimp_uwb_status->quality, blimp_uwb_status->valid);
}

/**
 * @brief Encode a blimp_uwb_status struct on a channel
 *
 * @param system_id ID of this system
 * @param component_id ID of this component (e.g. 200 for IMU)
 * @param chan The MAVLink channel this message will be sent over
 * @param msg The MAVLink message to compress the data into
 * @param blimp_uwb_status C-struct to read the message contents from
 */
static inline uint16_t mavlink_msg_blimp_uwb_status_encode_chan(uint8_t system_id, uint8_t component_id, uint8_t chan, mavlink_message_t* msg, const mavlink_blimp_uwb_status_t* blimp_uwb_status)
{
    return mavlink_msg_blimp_uwb_status_pack_chan(system_id, component_id, chan, msg, blimp_uwb_status->time_usec, blimp_uwb_status->x_m, blimp_uwb_status->y_m, blimp_uwb_status->z_m, blimp_uwb_status->age_ms, blimp_uwb_status->quality, blimp_uwb_status->valid);
}

/**
 * @brief Encode a blimp_uwb_status struct with provided status structure
 *
 * @param system_id ID of this system
 * @param component_id ID of this component (e.g. 200 for IMU)
 * @param status MAVLink status structure
 * @param msg The MAVLink message to compress the data into
 * @param blimp_uwb_status C-struct to read the message contents from
 */
static inline uint16_t mavlink_msg_blimp_uwb_status_encode_status(uint8_t system_id, uint8_t component_id, mavlink_status_t* _status, mavlink_message_t* msg, const mavlink_blimp_uwb_status_t* blimp_uwb_status)
{
    return mavlink_msg_blimp_uwb_status_pack_status(system_id, component_id, _status, msg,  blimp_uwb_status->time_usec, blimp_uwb_status->x_m, blimp_uwb_status->y_m, blimp_uwb_status->z_m, blimp_uwb_status->age_ms, blimp_uwb_status->quality, blimp_uwb_status->valid);
}

/**
 * @brief Send a blimp_uwb_status message
 * @param chan MAVLink channel to send the message
 *
 * @param time_usec [us] Timestamp on the bridge.
 * @param x_m [m] X in local hall frame.
 * @param y_m [m] Y in local hall frame.
 * @param z_m [m] Z in local hall frame.
 * @param age_ms [ms] Data age at send time.
 * @param quality [%] Fix quality, 0..100.
 * @param valid  1 if fix is valid.
 */
#ifdef MAVLINK_USE_CONVENIENCE_FUNCTIONS

static inline void mavlink_msg_blimp_uwb_status_send(mavlink_channel_t chan, uint64_t time_usec, float x_m, float y_m, float z_m, uint16_t age_ms, uint8_t quality, uint8_t valid)
{
#if MAVLINK_NEED_BYTE_SWAP || !MAVLINK_ALIGNED_FIELDS
    char buf[MAVLINK_MSG_ID_BLIMP_UWB_STATUS_LEN];
    _mav_put_uint64_t(buf, 0, time_usec);
    _mav_put_float(buf, 8, x_m);
    _mav_put_float(buf, 12, y_m);
    _mav_put_float(buf, 16, z_m);
    _mav_put_uint16_t(buf, 20, age_ms);
    _mav_put_uint8_t(buf, 22, quality);
    _mav_put_uint8_t(buf, 23, valid);

    _mav_finalize_message_chan_send(chan, MAVLINK_MSG_ID_BLIMP_UWB_STATUS, buf, MAVLINK_MSG_ID_BLIMP_UWB_STATUS_MIN_LEN, MAVLINK_MSG_ID_BLIMP_UWB_STATUS_LEN, MAVLINK_MSG_ID_BLIMP_UWB_STATUS_CRC);
#else
    mavlink_blimp_uwb_status_t packet;
    packet.time_usec = time_usec;
    packet.x_m = x_m;
    packet.y_m = y_m;
    packet.z_m = z_m;
    packet.age_ms = age_ms;
    packet.quality = quality;
    packet.valid = valid;

    _mav_finalize_message_chan_send(chan, MAVLINK_MSG_ID_BLIMP_UWB_STATUS, (const char *)&packet, MAVLINK_MSG_ID_BLIMP_UWB_STATUS_MIN_LEN, MAVLINK_MSG_ID_BLIMP_UWB_STATUS_LEN, MAVLINK_MSG_ID_BLIMP_UWB_STATUS_CRC);
#endif
}

/**
 * @brief Send a blimp_uwb_status message
 * @param chan MAVLink channel to send the message
 * @param struct The MAVLink struct to serialize
 */
static inline void mavlink_msg_blimp_uwb_status_send_struct(mavlink_channel_t chan, const mavlink_blimp_uwb_status_t* blimp_uwb_status)
{
#if MAVLINK_NEED_BYTE_SWAP || !MAVLINK_ALIGNED_FIELDS
    mavlink_msg_blimp_uwb_status_send(chan, blimp_uwb_status->time_usec, blimp_uwb_status->x_m, blimp_uwb_status->y_m, blimp_uwb_status->z_m, blimp_uwb_status->age_ms, blimp_uwb_status->quality, blimp_uwb_status->valid);
#else
    _mav_finalize_message_chan_send(chan, MAVLINK_MSG_ID_BLIMP_UWB_STATUS, (const char *)blimp_uwb_status, MAVLINK_MSG_ID_BLIMP_UWB_STATUS_MIN_LEN, MAVLINK_MSG_ID_BLIMP_UWB_STATUS_LEN, MAVLINK_MSG_ID_BLIMP_UWB_STATUS_CRC);
#endif
}

#if MAVLINK_MSG_ID_BLIMP_UWB_STATUS_LEN <= MAVLINK_MAX_PAYLOAD_LEN
/*
  This variant of _send() can be used to save stack space by reusing
  memory from the receive buffer.  The caller provides a
  mavlink_message_t which is the size of a full mavlink message. This
  is usually the receive buffer for the channel, and allows a reply to an
  incoming message with minimum stack space usage.
 */
static inline void mavlink_msg_blimp_uwb_status_send_buf(mavlink_message_t *msgbuf, mavlink_channel_t chan,  uint64_t time_usec, float x_m, float y_m, float z_m, uint16_t age_ms, uint8_t quality, uint8_t valid)
{
#if MAVLINK_NEED_BYTE_SWAP || !MAVLINK_ALIGNED_FIELDS
    char *buf = (char *)msgbuf;
    _mav_put_uint64_t(buf, 0, time_usec);
    _mav_put_float(buf, 8, x_m);
    _mav_put_float(buf, 12, y_m);
    _mav_put_float(buf, 16, z_m);
    _mav_put_uint16_t(buf, 20, age_ms);
    _mav_put_uint8_t(buf, 22, quality);
    _mav_put_uint8_t(buf, 23, valid);

    _mav_finalize_message_chan_send(chan, MAVLINK_MSG_ID_BLIMP_UWB_STATUS, buf, MAVLINK_MSG_ID_BLIMP_UWB_STATUS_MIN_LEN, MAVLINK_MSG_ID_BLIMP_UWB_STATUS_LEN, MAVLINK_MSG_ID_BLIMP_UWB_STATUS_CRC);
#else
    mavlink_blimp_uwb_status_t *packet = (mavlink_blimp_uwb_status_t *)msgbuf;
    packet->time_usec = time_usec;
    packet->x_m = x_m;
    packet->y_m = y_m;
    packet->z_m = z_m;
    packet->age_ms = age_ms;
    packet->quality = quality;
    packet->valid = valid;

    _mav_finalize_message_chan_send(chan, MAVLINK_MSG_ID_BLIMP_UWB_STATUS, (const char *)packet, MAVLINK_MSG_ID_BLIMP_UWB_STATUS_MIN_LEN, MAVLINK_MSG_ID_BLIMP_UWB_STATUS_LEN, MAVLINK_MSG_ID_BLIMP_UWB_STATUS_CRC);
#endif
}
#endif

#endif

// MESSAGE BLIMP_UWB_STATUS UNPACKING


/**
 * @brief Get field time_usec from blimp_uwb_status message
 *
 * @return [us] Timestamp on the bridge.
 */
static inline uint64_t mavlink_msg_blimp_uwb_status_get_time_usec(const mavlink_message_t* msg)
{
    return _MAV_RETURN_uint64_t(msg,  0);
}

/**
 * @brief Get field x_m from blimp_uwb_status message
 *
 * @return [m] X in local hall frame.
 */
static inline float mavlink_msg_blimp_uwb_status_get_x_m(const mavlink_message_t* msg)
{
    return _MAV_RETURN_float(msg,  8);
}

/**
 * @brief Get field y_m from blimp_uwb_status message
 *
 * @return [m] Y in local hall frame.
 */
static inline float mavlink_msg_blimp_uwb_status_get_y_m(const mavlink_message_t* msg)
{
    return _MAV_RETURN_float(msg,  12);
}

/**
 * @brief Get field z_m from blimp_uwb_status message
 *
 * @return [m] Z in local hall frame.
 */
static inline float mavlink_msg_blimp_uwb_status_get_z_m(const mavlink_message_t* msg)
{
    return _MAV_RETURN_float(msg,  16);
}

/**
 * @brief Get field age_ms from blimp_uwb_status message
 *
 * @return [ms] Data age at send time.
 */
static inline uint16_t mavlink_msg_blimp_uwb_status_get_age_ms(const mavlink_message_t* msg)
{
    return _MAV_RETURN_uint16_t(msg,  20);
}

/**
 * @brief Get field quality from blimp_uwb_status message
 *
 * @return [%] Fix quality, 0..100.
 */
static inline uint8_t mavlink_msg_blimp_uwb_status_get_quality(const mavlink_message_t* msg)
{
    return _MAV_RETURN_uint8_t(msg,  22);
}

/**
 * @brief Get field valid from blimp_uwb_status message
 *
 * @return  1 if fix is valid.
 */
static inline uint8_t mavlink_msg_blimp_uwb_status_get_valid(const mavlink_message_t* msg)
{
    return _MAV_RETURN_uint8_t(msg,  23);
}

/**
 * @brief Decode a blimp_uwb_status message into a struct
 *
 * @param msg The message to decode
 * @param blimp_uwb_status C-struct to decode the message contents into
 */
static inline void mavlink_msg_blimp_uwb_status_decode(const mavlink_message_t* msg, mavlink_blimp_uwb_status_t* blimp_uwb_status)
{
#if MAVLINK_NEED_BYTE_SWAP || !MAVLINK_ALIGNED_FIELDS
    blimp_uwb_status->time_usec = mavlink_msg_blimp_uwb_status_get_time_usec(msg);
    blimp_uwb_status->x_m = mavlink_msg_blimp_uwb_status_get_x_m(msg);
    blimp_uwb_status->y_m = mavlink_msg_blimp_uwb_status_get_y_m(msg);
    blimp_uwb_status->z_m = mavlink_msg_blimp_uwb_status_get_z_m(msg);
    blimp_uwb_status->age_ms = mavlink_msg_blimp_uwb_status_get_age_ms(msg);
    blimp_uwb_status->quality = mavlink_msg_blimp_uwb_status_get_quality(msg);
    blimp_uwb_status->valid = mavlink_msg_blimp_uwb_status_get_valid(msg);
#else
        uint8_t len = msg->len < MAVLINK_MSG_ID_BLIMP_UWB_STATUS_LEN? msg->len : MAVLINK_MSG_ID_BLIMP_UWB_STATUS_LEN;
        memset(blimp_uwb_status, 0, MAVLINK_MSG_ID_BLIMP_UWB_STATUS_LEN);
    memcpy(blimp_uwb_status, _MAV_PAYLOAD(msg), len);
#endif
}
