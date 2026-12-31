/*
  MHZ19.cpp - MH-Z19 CO2 sensor library for ESP8266 or Arduino
  version 1.0

  License MIT
*/

#include "MHZ19.h"
#include "Arduino.h"

#define WAIT_READ_TIMES 100
#define WAIT_READ_DELAY 10

// public

MHZ19::MHZ19()
{
}

MHZ19::MHZ19(int rx, int tx)
{
	begin(rx, tx);
}

MHZ19::MHZ19(int pwm){
	begin(pwm);
}

MHZ19::~MHZ19()
{
	delete _serial;
}

void MHZ19::begin(int rx, int tx)
{
	_rx_pin = rx;
	_tx_pin = tx;
}

void MHZ19::begin(int pwm){
	_pwm_pin = pwm;
}

void MHZ19::setAutoCalibration(boolean autocalib)
{
	writeCommand(autocalib ? autocalib_on : autocalib_off);
}

void MHZ19::calibrateZero()
{
	uint8_t response[MHZ19::RESPONSE_CNT] = {};
	writeCommand(zerocalib, response);
}

void MHZ19::calibrateSpan(int ppm)
{
	if (ppm < 1000)
		return;

	uint8_t cmd[MHZ19::REQUEST_CNT];
	for (int i = 0; i < MHZ19::REQUEST_CNT; i++)
	{
		cmd[i] = spancalib[i];
	}
	cmd[3] = (uint8_t)(ppm / 256);
	cmd[4] = (uint8_t)(ppm % 256);
	writeCommand(cmd);
}

/* undocumented function */
int MHZ19::getStatus()
{
	measurement_t m = getMeasurement();
	return m.state;
}

/* undocumented function, seems not to work with MH-Z19B */
boolean MHZ19::isWarming()
{
	return (getStatus()<= 1);
}

//protected
void MHZ19::writeCommand(uint8_t cmd[])
{
	writeCommand(cmd, NULL);
}

// Uses the persistent serial too: a temporary SoftwareSerial on the same pins
// would detach the RX interrupt on destruction and break non-blocking reads.
void MHZ19::writeCommand(uint8_t cmd[], uint8_t *response)
{
	sendCommand(cmd);

	if (response != NULL)
	{
		for (int i = 0; i < WAIT_READ_TIMES; i++)
		{
			receiveAvailableBytes();
			if (findValidFrame(response))
			{
				return;
			}
			yield();
			delay(WAIT_READ_DELAY);
		}
		Serial.println("error: can't get MH-Z19 response.");
	}
}

void MHZ19::ensureSerial()
{
	if (_serial == nullptr)
	{
		_serial = new SoftwareSerial(_rx_pin, _tx_pin);
		_serial->begin(9600);
	}
}

void MHZ19::sendCommand(uint8_t cmd[])
{
	ensureSerial();
	// drop a late response to an earlier command so it is not read as the answer to this one
	while (_serial->available() > 0)
	{
		_serial->read();
	}
	_receivedLength = 0;
	_lastFrameOffset = 0;
	_isLastChecksumAssumed = false;
	_expectedCommand = cmd[2];
	_lastByteMillis = millis();
	_serial->write(cmd, REQUEST_CNT);
	_serial->write(mhz19_checksum(cmd));
	_serial->flush();
}

void MHZ19::requestMeasurement()
{
	sendCommand(getppm);
}

boolean MHZ19::isResponseAvailable()
{
	ensureSerial();
	receiveAvailableBytes();
	uint8_t frame[MHZ19::RESPONSE_CNT];
	return findValidFrame(frame) || _receivedLength >= MHZ19::RECEIVE_LIMIT;
}

measurement_t MHZ19::readResponse()
{
	receiveAvailableBytes();
	uint8_t frame[MHZ19::RESPONSE_CNT] = {};
	findValidFrame(frame);
	return parseResponse(frame);
}

void MHZ19::captureAvailableResponse()
{
	ensureSerial();
	receiveAvailableBytes();
}

size_t MHZ19::copyLastResponse(uint8_t buffer[]) const
{
	memcpy(buffer, _received, _receivedLength);
	return _receivedLength;
}

size_t MHZ19::getLastFrameOffset() const
{
	return _lastFrameOffset;
}

boolean MHZ19::isLastChecksumAssumed() const
{
	return _isLastChecksumAssumed;
}

void MHZ19::receiveAvailableBytes()
{
	while (_receivedLength < MHZ19::RECEIVE_LIMIT && _serial->available() > 0)
	{
		_received[_receivedLength++] = _serial->read();
		_lastByteMillis = millis();
	}
}

boolean MHZ19::findValidFrame(uint8_t frame[])
{
	for (size_t offset = 0; offset + MHZ19::RESPONSE_CNT <= _receivedLength; offset++)
	{
		uint8_t* candidate = &_received[offset];
		if (candidate[0] == 0xff && candidate[1] == _expectedCommand && mhz19_checksum(candidate) == candidate[MHZ19::RESPONSE_CNT - 1])
		{
			memcpy(frame, candidate, MHZ19::RESPONSE_CNT);
			_lastFrameOffset = offset;
			_isLastChecksumAssumed = false;
			return true;
		}
	}
	return findFrameMissingFinalFF(frame);
}

boolean MHZ19::findFrameMissingFinalFF(uint8_t frame[])
{
	const size_t lengthWithoutChecksum = MHZ19::RESPONSE_CNT - 1;
	if (_receivedLength < lengthWithoutChecksum || millis() - _lastByteMillis < FINAL_BYTE_WAIT_MS)
	{
		return false;
	}
	size_t offset = _receivedLength - lengthWithoutChecksum;
	uint8_t* candidate = &_received[offset];
	if (candidate[0] != 0xff || candidate[1] != _expectedCommand || mhz19_checksum(candidate) != 0xff)
	{
		return false;
	}
	memcpy(frame, candidate, lengthWithoutChecksum);
	frame[lengthWithoutChecksum] = 0xff;
	_lastFrameOffset = offset;
	_isLastChecksumAssumed = true;
	return true;
}

//private

measurement_t MHZ19::parseResponse(uint8_t buf[])
{
	measurement_t measurement = {};
	if (buf[0] == 0xff && buf[1] == 0x86 && mhz19_checksum(buf) == buf[MHZ19::RESPONSE_CNT - 1])
	{
		measurement.co2_ppm = buf[2] * 256 + buf[3];
		measurement.temperature = buf[4] - 40;
		measurement.state = buf[5];
	}
	else
	{
		measurement.co2_ppm = measurement.temperature = measurement.state = -1;
	}
	return measurement;
}

measurement_t MHZ19::getMeasurement()
{
	uint8_t buf[MHZ19::RESPONSE_CNT];
	for (int i = 0; i < MHZ19::RESPONSE_CNT; i++)
	{
		buf[i] = 0x0;
	}

	writeCommand(getppm, buf);
	return parseResponse(buf);
}

int MHZ19::getPpmPwm()
{
	unsigned long th, tl, ppm = 0;

	do
	{
		th = pulseIn(_pwm_pin, HIGH, 1004000) / 1000;
		tl = 1004 - th;
		switch (PWM_DATA_SELECT)
		{
		case MHZ19_PWM_DATA::CALC_2000_PPM:
			ppm = 2000 * (th - 2) / (th + tl - 4);
			break;
		case MHZ19_PWM_DATA::CALC_5000_PPM:
			ppm = 5000 * (th - 2) / (th + tl - 4);
			break;
		}
	} while (th == 0);

	return ppm;
}

void MHZ19::setPwmData(MHZ19_PWM_DATA type)
{
	PWM_DATA_SELECT = type;
}

uint8_t MHZ19::mhz19_checksum(uint8_t com[])
{
	uint8_t sum = 0x00;
	for (int i = 1; i < MHZ19::REQUEST_CNT; i++)
	{
		sum += com[i];
	}
	sum = 0xff - sum + 0x01;
	return sum;
}
