/**
 * @file alg_ringbuf.h
 * @brief 纯 C11 O(1) 2 的幂次无锁单写单读（SPSC）字节环形缓冲区
 */

#ifndef ALG_RINGBUF_H
#define ALG_RINGBUF_H

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

#ifdef __cplusplus
extern "C"
{
#endif

  /**
 * @brief 2 的幂次容量字节环形缓冲区（单写者 head、单读者 tail）
 */
  typedef struct
  {
    uint8_t *storage;
    uint32_t mask;
    volatile uint32_t head;
    volatile uint32_t tail;
    uint32_t drop_bytes;
  } AlgRingBuf;

  /**
 * @brief 初始化环形缓冲区（capacity 必须为 >= 2 的 2 的幂次）
 */
  bool AlgRingBufInit(AlgRingBuf *rb, uint8_t *storage, uint32_t capacity);

  /**
 * @brief 清空缓冲区游标与丢弃计数（仅在无并发读写时调用）
 */
  void AlgRingBufReset(AlgRingBuf *rb);

  /**
 * @brief 查询当前可读字节数
 */
  uint32_t AlgRingBufReadable(const AlgRingBuf *rb);

  /**
 * @brief 查询当前可写剩余字节数
 */
  uint32_t AlgRingBufWritable(const AlgRingBuf *rb);

  /**
 * @brief 批量写入数据（满时截断剩余字节并累加 drop_bytes，返回实际写入字节数）
 */
  uint32_t AlgRingBufWrite(AlgRingBuf *rb, const uint8_t *data, uint32_t len);

  /**
 * @brief 从队头偏移 offset 处预览连续 len 字节拷贝至 out（不推进 tail）
 * @return true 缓冲区字节数足够并完成拷贝; false 字节不足或参数非法
 */
  bool AlgRingBufPeek(const AlgRingBuf *rb, uint32_t offset, uint8_t *out, uint32_t len);

  /**
 * @brief 读取单字节预览（offset 相对当前队头）
 */
  bool AlgRingBufPeekByte(const AlgRingBuf *rb, uint32_t offset, uint8_t *out);

  /**
 * @brief 批量读取并消费最多 len 字节（返回实际读取字节数）
 */
  uint32_t AlgRingBufRead(AlgRingBuf *rb, uint8_t *out, uint32_t len);

  /**
 * @brief O(1) 丢弃队头 count 字节（超过可读量时清空至可读上限）
 */
  void AlgRingBufSkip(AlgRingBuf *rb, uint32_t count);

#ifdef __cplusplus
}
#endif

#endif // ALG_RINGBUF_H
