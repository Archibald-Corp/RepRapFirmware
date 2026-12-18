/*
 * MoteusProtocol.cpp
 *
 * mjbots moteus motor controllers over CAN-FD.
 */

#include "MoteusProtocol.h"

#if SUPPORT_CAN_EXPANSION && DUAL_CAN

#include <CanMessageBuffer.h>
#include <General/Portability.h>

void MoteusProtocol::GetTiming(CanTiming& timing) const noexcept
{
	timing.SetDefaults(BitRate);					// this also disables bit rate switching
	timing.SetNormalSamplePoint(SamplePoint);
}

void MoteusProtocol::SetupFilters(CanTransport& bus) const noexcept
{
	// Receive all messages in FIFO 0. Replies are matched against the servo and host IDs when they are parsed.
	bus.SetShortFilter(0, CanRxQueue::fifo0, 0, 0);
	bus.SetExtendedFilter(0, CanRxQueue::fifo0, 0, 0);
}

// A frame's data is a list of subframes. A write is a type byte, a start register and the values; a read is a type byte and a
// start register. The type byte holds what to do in bits 4-7, the value type in bits 2-3 and the register count in bits 0-1.
namespace Subframe
{
	constexpr uint8_t Write = 0x00;
	constexpr uint8_t Read = 0x10;
	constexpr uint8_t Reply = 0x20;
	constexpr uint8_t Nop = 0x50;					// also pads a frame to a legal CAN-FD length

	constexpr uint8_t Int8 = 0x00;
	constexpr uint8_t Float = 0x0c;

	constexpr uint8_t WhatMask = 0xf0;
	constexpr uint8_t ValueTypeMask = 0x0c;
	constexpr uint8_t CountMask = 0x03;

	constexpr size_t MaxRegisters = 3;				// so the count fits in bits 0-1
	constexpr uint16_t MaxRegister = 0x7F;			// so the register number fits in one byte
}

// CAN ID: bit 15 asks for a reply, bits 8-14 are the source (us), bits 0-6 the destination (the servo)
namespace FrameId
{
	constexpr uint32_t ReplyWanted = 0x8000;
	constexpr unsigned int SourceShift = 8;
	constexpr uint32_t MaxStandardId = 0x7FF;		// larger IDs need a 29-bit extended ID
}

// Return the shortest legal CAN-FD data length that holds 'length' bytes
static size_t PaddedLength(size_t length) noexcept
{
	if (length <= 8)
	{
		return length;								// 0 to 8 are all legal
	}
	constexpr size_t LongerLengths[] = { 12, 16, 20, 24, 32, 48, 64 };
	for (size_t legal : LongerLengths)
	{
		if (length <= legal)
		{
			return legal;
		}
	}
	return 64;										// not reached: FrameWriter never writes more than 64 bytes
}

namespace
{
	// Writes a moteus frame from left to right. Errors are remembered, and Finish refuses the frame if there were any.
	class FrameWriter
	{
	public:
		FrameWriter(CanMessageBuffer& p_buf, uint8_t p_servoId) noexcept : buf(p_buf), servoId(p_servoId) { }

		// Must be followed by exactly 'count' values
		void WriteHeader(uint8_t valueType, size_t count, uint16_t startRegister) noexcept
		{
			Header(Subframe::Write, valueType, count, startRegister);
			valuesOwed = count;
			typeOwed = valueType;
		}

		// The servo sends the values back in its reply
		void ReadHeader(uint8_t valueType, size_t count, uint16_t startRegister) noexcept
		{
			Header(Subframe::Read, valueType, count, startRegister);
			replyWanted = true;
		}

		void Int8(int8_t value) noexcept
		{
			TakeValue(Subframe::Int8);
			Byte((uint8_t)value);
		}

		void Float(float value) noexcept
		{
			TakeValue(Subframe::Float);
			if (length + sizeof(float) > MoteusProtocol::MaxDataLength)
			{
				ok = false;
				return;
			}
			StoreLEF32(&buf.msg.raw[length], value);	// little-endian, and safe at any alignment
			length += sizeof(float);
		}

		bool Finish() noexcept;

	private:
		void Header(uint8_t what, uint8_t valueType, size_t count, uint16_t startRegister) noexcept
		{
			if (valuesOwed != 0 || count == 0 || count > Subframe::MaxRegisters || startRegister > Subframe::MaxRegister)
			{
				ok = false;							// the last write is short of values, or this header needs more than two bytes
			}
			Byte(what | valueType | (uint8_t)count);
			Byte((uint8_t)startRegister);
		}

		void TakeValue(uint8_t valueType) noexcept
		{
			if (valuesOwed == 0 || valueType != typeOwed)
			{
				ok = false;
			}
			else
			{
				--valuesOwed;
			}
		}

		void Byte(uint8_t b) noexcept
		{
			if (length >= MoteusProtocol::MaxDataLength)
			{
				ok = false;
				return;
			}
			buf.msg.raw[length++] = b;
		}

		CanMessageBuffer& buf;
		const uint8_t servoId;
		size_t length = 0;							// also where the next byte goes
		size_t valuesOwed = 0;						// values the last write header still expects
		uint8_t typeOwed = 0;
		bool replyWanted = false;
		bool ok = true;
	};

	// Pad the frame, then set its ID and flags. Returns false if the frame must not be sent.
	bool FrameWriter::Finish() noexcept
	{
		if (!ok || valuesOwed != 0)
		{
			return false;
		}

		const size_t paddedLength = PaddedLength(length);
		while (length < paddedLength)
		{
			buf.msg.raw[length++] = Subframe::Nop;	// moteus would read zeros as a write subframe
		}

		const uint32_t id = (replyWanted ? FrameId::ReplyWanted : 0) | ((uint32_t)Moteus::DefaultHostId << FrameId::SourceShift) | servoId;
		buf.id.SetReceivedId(id);					// CanId's other setters build Duet-format IDs
		buf.extId = (id > FrameId::MaxStandardId);

		// Set every flag, because a buffer last used for a Duet message would have useBrs = 1
		buf.dataLength = length;
		buf.fdMode = 1;
		buf.useBrs = 0;
		buf.remote = 0;
		buf.marker = 0;
		buf.reportInFifo = 0;
		return true;
	}
}

// Ask for every register that ServoState holds
static void AddStateQuery(FrameWriter& frame) noexcept
{
	frame.ReadHeader(Subframe::Int8, 1, Moteus::Register::Mode);
	frame.ReadHeader(Subframe::Float, 3, Moteus::Register::Position);			// position, velocity, torque
	frame.ReadHeader(Subframe::Float, 2, Moteus::Register::Voltage);			// voltage, temperature
	frame.ReadHeader(Subframe::Int8, 1, Moteus::Register::Fault);
}

// Also the only way to take a servo out of fault or timeout mode
bool Moteus::MakeStop(CanMessageBuffer& buf, uint8_t servoId, bool query) noexcept
{
	FrameWriter frame(buf, servoId);

	frame.WriteHeader(Subframe::Int8, 1, Register::Mode);
	frame.Int8((int8_t)Mode::stopped);

	if (query)
	{
		AddStateQuery(frame);
	}
	return frame.Finish();
}

// moteus requires the mode to be the first register written in a command
bool Moteus::MakePosition(CanMessageBuffer& buf, uint8_t servoId, float position, float velocity, float maxTorque, bool query) noexcept
{
	FrameWriter frame(buf, servoId);

	frame.WriteHeader(Subframe::Int8, 1, Register::Mode);
	frame.Int8((int8_t)Mode::position);

	frame.WriteHeader(Subframe::Float, 2, Register::CommandPosition);			// command position then command velocity
	frame.Float(position);
	frame.Float(velocity);

	frame.WriteHeader(Subframe::Float, 1, Register::CommandMaxTorque);
	frame.Float(maxTorque);

	if (query)
	{
		AddStateQuery(frame);
	}
	return frame.Finish();
}

bool Moteus::MakeQuery(CanMessageBuffer& buf, uint8_t servoId) noexcept
{
	FrameWriter frame(buf, servoId);
	AddStateQuery(frame);
	return frame.Finish();
}

namespace
{
	// Reads a moteus reply from left to right. Reading past the end gives zeros and clears ok.
	class FrameReader
	{
	public:
		explicit FrameReader(const CanMessageBuffer& buf) noexcept
			: data(buf.msg.raw), length((buf.dataLength < sizeof(buf.msg.raw)) ? buf.dataLength : sizeof(buf.msg.raw)) { }

		bool AtEnd() const noexcept { return pos >= length; }
		bool Ok() const noexcept { return ok; }
		size_t Remaining() const noexcept { return length - pos; }

		uint8_t Byte() noexcept
		{
			if (pos >= length)
			{
				ok = false;
				return 0;
			}
			return data[pos++];
		}

		float Float() noexcept
		{
			if (pos + sizeof(float) > length)
			{
				ok = false;
				pos = length;
				return 0.0;
			}
			const float value = LoadLEF32(&data[pos]);
			pos += sizeof(float);
			return value;
		}

		// 7 bits per byte, low bits first; bit 7 set means another byte follows. A 32-bit value takes at most 5 bytes.
		uint32_t Varuint() noexcept
		{
			uint32_t value = 0;
			for (unsigned int shift = 0; shift < 35; shift += 7)
			{
				const uint8_t b = Byte();
				value |= (uint32_t)(b & 0x7F) << shift;
				if ((b & 0x80) == 0)
				{
					return value;
				}
			}
			ok = false;
			return 0;
		}

	private:
		const uint8_t *_ecv_array data;
		size_t length;
		size_t pos = 0;
		bool ok = true;
	};
}

// Put one value into the matching ServoState field. Registers we don't track are ignored.
static void Store(Moteus::ServoState& state, uint16_t reg, float value) noexcept
{
	switch (reg)
	{
	case Moteus::Register::Mode:			state.mode = (uint8_t)(int)value; break;		// via int: a negative float straight to uint8_t is undefined
	case Moteus::Register::Fault:			state.fault = (uint8_t)(int)value; break;
	case Moteus::Register::Position:		state.position = value; break;
	case Moteus::Register::Velocity:		state.velocity = value; break;
	case Moteus::Register::Torque:			state.torque = value; break;
	case Moteus::Register::Voltage:			state.voltage = value; break;
	case Moteus::Register::Temperature:		state.temperature = value; break;
	default:								break;
	}
}

// We ask for int8 and float registers only, so a reply in any other value type is refused
bool Moteus::ParseReply(const CanMessageBuffer& buf, uint8_t servoId, ServoState& state, uint8_t hostId) noexcept
{
	// A reply comes from the servo to us, without the reply bit
	if (buf.id.GetWholeId() != (((uint32_t)servoId << FrameId::SourceShift) | hostId))
	{
		return false;
	}

	FrameReader frame(buf);
	while (!frame.AtEnd())
	{
		const uint8_t type = frame.Byte();
		if (type == Subframe::Nop)
		{
			continue;
		}
		if ((type & Subframe::WhatMask) != Subframe::Reply)
		{
			return false;									// an error subframe, or something that doesn't belong in a reply
		}

		const uint8_t valueType = type & Subframe::ValueTypeMask;
		size_t count = type & Subframe::CountMask;
		if (count == 0)
		{
			count = frame.Varuint();						// too many registers for the type byte
		}
		uint32_t reg = frame.Varuint();

		// Check the whole subframe is there before storing any of it. Divide rather than multiply, so a huge count can't wrap round.
		const size_t valueSize = (valueType == Subframe::Float) ? sizeof(float) : (valueType == Subframe::Int8) ? 1 : 0;
		if (!frame.Ok() || valueSize == 0 || count > frame.Remaining() / valueSize)
		{
			return false;
		}

		for (size_t i = 0; i < count; ++i, ++reg)
		{
			const float value = (valueType == Subframe::Float) ? frame.Float() : (float)(int8_t)frame.Byte();
			Store(state, (uint16_t)reg, value);
		}
	}
	return true;
}

#endif	// SUPPORT_CAN_EXPANSION && DUAL_CAN
