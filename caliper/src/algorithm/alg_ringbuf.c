#include "alg_ringbuf.h"

#include <stdatomic.h>
#include <string.h>

static bool AlgRingBufIsPowerOfTwo(uint32_t value)
{
  return (value >= 2U) && ((value & (value - 1U)) == 0U);
}

bool AlgRingBufInit(AlgRingBuf *rb, uint8_t *storage, uint32_t capacity)
{
  if (rb == NULL || storage == NULL || !AlgRingBufIsPowerOfTwo(capacity))
  {
    return false;
  }
  rb->storage = storage;
  rb->mask = capacity - 1U;
  rb->head = 0U;
  rb->tail = 0U;
  rb->drop_bytes = 0U;
  return true;
}

void AlgRingBufReset(AlgRingBuf *rb)
{
  if (rb == NULL)
  {
    return;
  }
  rb->head = 0U;
  rb->tail = 0U;
  rb->drop_bytes = 0U;
}

uint32_t AlgRingBufReadable(const AlgRingBuf *rb)
{
  if (rb == NULL || rb->storage == NULL)
  {
    return 0U;
  }
  uint32_t head = rb->head;
  atomic_thread_fence(memory_order_acquire);
  uint32_t tail = rb->tail;
  return head - tail;
}

uint32_t AlgRingBufWritable(const AlgRingBuf *rb)
{
  if (rb == NULL || rb->storage == NULL)
  {
    return 0U;
  }
  uint32_t capacity = rb->mask + 1U;
  uint32_t used = rb->head - rb->tail;
  return (used >= capacity) ? 0U : (capacity - used);
}

uint32_t AlgRingBufWrite(AlgRingBuf *rb, const uint8_t *data, uint32_t len)
{
  if (rb == NULL || rb->storage == NULL || data == NULL || len == 0U)
  {
    return 0U;
  }

  uint32_t capacity = rb->mask + 1U;
  uint32_t head = rb->head;
  uint32_t tail = rb->tail;
  atomic_thread_fence(memory_order_acquire);

  uint32_t used = head - tail;
  uint32_t free_space = (used >= capacity) ? 0U : (capacity - used);
  uint32_t to_write = (len <= free_space) ? len : free_space;
  if (to_write < len)
  {
    rb->drop_bytes += (len - to_write);
  }
  if (to_write == 0U)
  {
    return 0U;
  }

  uint32_t idx = head & rb->mask;
  uint32_t first = capacity - idx;
  if (first > to_write)
  {
    first = to_write;
  }
  memcpy(&rb->storage[idx], data, first);
  uint32_t second = to_write - first;
  if (second > 0U)
  {
    memcpy(&rb->storage[0], data + first, second);
  }

  atomic_thread_fence(memory_order_release);
  rb->head = head + to_write;
  return to_write;
}

bool AlgRingBufPeek(const AlgRingBuf *rb, uint32_t offset, uint8_t *out, uint32_t len)
{
  if (rb == NULL || rb->storage == NULL || out == NULL)
  {
    return false;
  }
  if (len == 0U)
  {
    return true;
  }

  uint32_t head = rb->head;
  atomic_thread_fence(memory_order_acquire);
  uint32_t tail = rb->tail;
  uint32_t avail = head - tail;
  if (offset > avail || len > (avail - offset))
  {
    return false;
  }

  uint32_t capacity = rb->mask + 1U;
  uint32_t idx = (tail + offset) & rb->mask;
  uint32_t first = capacity - idx;
  if (first > len)
  {
    first = len;
  }
  memcpy(out, &rb->storage[idx], first);
  uint32_t second = len - first;
  if (second > 0U)
  {
    memcpy(out + first, &rb->storage[0], second);
  }
  return true;
}

bool AlgRingBufPeekByte(const AlgRingBuf *rb, uint32_t offset, uint8_t *out)
{
  if (rb == NULL || rb->storage == NULL || out == NULL)
  {
    return false;
  }

  uint32_t head = rb->head;
  atomic_thread_fence(memory_order_acquire);
  uint32_t tail = rb->tail;
  if (offset >= (head - tail))
  {
    return false;
  }

  *out = rb->storage[(tail + offset) & rb->mask];
  return true;
}

uint32_t AlgRingBufRead(AlgRingBuf *rb, uint8_t *out, uint32_t len)
{
  if (rb == NULL || rb->storage == NULL || out == NULL || len == 0U)
  {
    return 0U;
  }

  uint32_t head = rb->head;
  atomic_thread_fence(memory_order_acquire);
  uint32_t tail = rb->tail;
  uint32_t avail = head - tail;
  uint32_t to_read = (len <= avail) ? len : avail;
  if (to_read == 0U)
  {
    return 0U;
  }

  uint32_t capacity = rb->mask + 1U;
  uint32_t idx = tail & rb->mask;
  uint32_t first = capacity - idx;
  if (first > to_read)
  {
    first = to_read;
  }
  memcpy(out, &rb->storage[idx], first);
  uint32_t second = to_read - first;
  if (second > 0U)
  {
    memcpy(out + first, &rb->storage[0], second);
  }

  atomic_thread_fence(memory_order_release);
  rb->tail = tail + to_read;
  return to_read;
}

void AlgRingBufSkip(AlgRingBuf *rb, uint32_t count)
{
  if (rb == NULL || rb->storage == NULL || count == 0U)
  {
    return;
  }

  uint32_t head = rb->head;
  atomic_thread_fence(memory_order_acquire);
  uint32_t tail = rb->tail;
  uint32_t avail = head - tail;
  uint32_t to_skip = (count <= avail) ? count : avail;

  atomic_thread_fence(memory_order_release);
  rb->tail = tail + to_skip;
}
