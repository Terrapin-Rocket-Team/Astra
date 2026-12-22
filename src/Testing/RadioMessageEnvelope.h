#ifndef RADIO_MESSAGE_ENVELOPE_H
#define RADIO_MESSAGE_ENVELOPE_H

#include <stddef.h>
#include <stdint.h>
#include <stdlib.h>
#include <string.h>

namespace astra
{
    /**
     * RadioMessageEnvelope: the line-level header the shared Astra-Support test
     * rig puts in front of a RadioMessage payload.
     *
     * The specification lives in Astra-Support (docs/radiomessage-envelope.md),
     * which owns the wire format for every repo it tests. This file is the C++
     * reference parser. It has no dependency on Astra or RadioMessage, so other
     * repos can copy it as-is.
     *
     * Wire format (one line, '\n' terminated):
     *
     *   RM/<ver>,<target>,<type>,<seq>,<len>,<crc>|<payload>
     *
     *   ver     envelope version, decimal. This parser accepts VERSION (1).
     *   target  system the packet is for, decimal 0-255. 0 = any system.
     *           IDs are assigned in the Astra-Support registry.
     *   type    RadioMessage Data type, decimal (HITLData = 9).
     *   seq     sender sequence number, decimal 0-65535, wraps.
     *   len     payload length in bytes, decimal.
     *   crc     CRC-16/CCITT-FALSE of the payload bytes, 4 hex digits.
     *   payload the RadioMessage encoding of the Data object (JSON for HITLData).
     *           It must not contain '\n'.
     */
    namespace RadioMessageEnvelope
    {
        static constexpr const char *PREFIX = "RM/"; // router prefix, stripped before parse()
        static constexpr uint8_t VERSION = 1;

        // System IDs. Keep in step with the Astra-Support registry
        // (astra_support/sim/radiomessage.py, SYSTEM_IDS).
        static constexpr uint8_t SYSTEM_ANY = 0;
        static constexpr uint8_t SYSTEM_ASTRA = 1;

        struct Header
        {
            uint8_t version = 0;
            uint8_t target = 0;
            uint8_t type = 0;
            uint16_t seq = 0;
            uint16_t length = 0;
            uint16_t crc = 0;
        };

        enum class Status : uint8_t
        {
            Ok = 0,
            NullInput,
            BadHeader,
            BadVersion,
            LengthMismatch,
            CrcMismatch,
        };

        // CRC-16/CCITT-FALSE: poly 0x1021, init 0xFFFF, no reflection, no final XOR.
        // Check value for "123456789" is 0x29B1.
        inline uint16_t crc16(const uint8_t *data, size_t len)
        {
            uint16_t crc = 0xFFFF;
            for (size_t i = 0; i < len; ++i)
            {
                crc ^= static_cast<uint16_t>(data[i]) << 8;
                for (uint8_t bit = 0; bit < 8; ++bit)
                    crc = (crc & 0x8000) ? static_cast<uint16_t>((crc << 1) ^ 0x1021) : static_cast<uint16_t>(crc << 1);
            }
            return crc;
        }

        // True when a packet addressed to `target` should be handled by system `self`.
        inline bool isForSystem(uint8_t target, uint8_t self)
        {
            return target == SYSTEM_ANY || target == self;
        }

        namespace detail
        {
            // Parse an unsigned number ending at `stop`; advances p past `stop`.
            inline bool parseField(const char *&p, char stop, int base, unsigned long maxValue, unsigned long &out)
            {
                // strtoul would accept a sign or leading spaces; the format allows neither.
                const char c = *p;
                const bool digit = (c >= '0' && c <= '9');
                const bool hexLetter = (c >= 'a' && c <= 'f') || (c >= 'A' && c <= 'F');
                if (!digit && !(base == 16 && hexLetter))
                    return false;
                char *end = nullptr;
                unsigned long v = strtoul(p, &end, base);
                if (end == p || *end != stop || v > maxValue)
                    return false;
                out = v;
                p = end + 1;
                return true;
            }
        }

        /**
         * Parse an envelope line with the "RM/" prefix already removed
         * (SerialMessageRouter strips it).
         *
         * On Ok, `header` is filled and `payload`/`payloadLen` point at the
         * payload inside `line`. Trailing '\r' after the payload is ignored.
         */
        inline Status parse(const char *line, Header &header, const char *&payload, size_t &payloadLen)
        {
            payload = nullptr;
            payloadLen = 0;
            if (!line)
                return Status::NullInput;

            const char *p = line;
            unsigned long v = 0;

            if (!detail::parseField(p, ',', 10, 255, v))
                return Status::BadHeader;
            header.version = static_cast<uint8_t>(v);
            if (header.version != VERSION)
                return Status::BadVersion;

            if (!detail::parseField(p, ',', 10, 255, v))
                return Status::BadHeader;
            header.target = static_cast<uint8_t>(v);
            if (!detail::parseField(p, ',', 10, 255, v))
                return Status::BadHeader;
            header.type = static_cast<uint8_t>(v);
            if (!detail::parseField(p, ',', 10, 65535, v))
                return Status::BadHeader;
            header.seq = static_cast<uint16_t>(v);
            if (!detail::parseField(p, ',', 10, 65535, v))
                return Status::BadHeader;
            header.length = static_cast<uint16_t>(v);
            if (!detail::parseField(p, '|', 16, 0xFFFF, v))
                return Status::BadHeader;
            header.crc = static_cast<uint16_t>(v);

            size_t available = strlen(p);
            while (available > 0 && (p[available - 1] == '\r' || p[available - 1] == '\n'))
                --available;
            if (available != header.length)
                return Status::LengthMismatch;
            if (crc16(reinterpret_cast<const uint8_t *>(p), available) != header.crc)
                return Status::CrcMismatch;

            payload = p;
            payloadLen = available;
            return Status::Ok;
        }

        inline const char *statusText(Status status)
        {
            switch (status)
            {
            case Status::Ok:
                return "ok";
            case Status::NullInput:
                return "null input";
            case Status::BadHeader:
                return "malformed header";
            case Status::BadVersion:
                return "unsupported version";
            case Status::LengthMismatch:
                return "length mismatch";
            case Status::CrcMismatch:
                return "CRC mismatch";
            }
            return "unknown";
        }
    } // namespace RadioMessageEnvelope
} // namespace astra

#endif // RADIO_MESSAGE_ENVELOPE_H
