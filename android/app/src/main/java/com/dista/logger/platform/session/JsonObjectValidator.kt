package com.dista.logger.platform.session

internal object JsonObjectValidator {
    private const val MAX_DEPTH = 16
    private const val CONTROL_CHAR_LIMIT = 0x20
    private const val HEX_DIGITS = 4

    fun isValidSingleJsonObject(input: String): Boolean = Cursor(input).parseRootObject()

    private class Cursor(
        private val text: String,
    ) {
        private var pos = 0

        private val atEnd: Boolean
            get() = pos >= text.length

        private fun skipWhitespace() {
            while (pos < text.length && text[pos] in " \t\r\n") {
                pos++
            }
        }

        fun parseRootObject(): Boolean {
            skipWhitespace()
            val ok = parseContainer('{', '}', depth = 0) { parseMember(1) }
            skipWhitespace()
            return ok && atEnd
        }

        private fun parseContainer(
            open: Char,
            close: Char,
            depth: Int,
            parseItem: () -> Boolean,
        ): Boolean {
            if (depth > MAX_DEPTH || !consume(open)) {
                return false
            }
            skipWhitespace()
            return consume(close) || parseDelimited(close, parseItem)
        }

        private fun parseMember(nextDepth: Int): Boolean {
            skipWhitespace()
            if (!parseString()) {
                return false
            }
            skipWhitespace()
            if (!consume(':')) {
                return false
            }
            skipWhitespace()
            return parseValue(nextDepth)
        }

        private fun parseDelimited(
            closing: Char,
            parseItem: () -> Boolean,
        ): Boolean {
            var valid = true
            var closed = false
            while (valid && !closed) {
                skipWhitespace()
                valid = parseItem()
                skipWhitespace()
                if (valid) {
                    if (consume(closing)) {
                        closed = true
                    } else {
                        valid = consume(',')
                    }
                }
            }
            return valid && closed
        }

        private fun parseValue(depth: Int): Boolean =
            if (atEnd) {
                false
            } else {
                when (text[pos]) {
                    '{' -> parseContainer('{', '}', depth) { parseMember(depth + 1) }
                    '[' -> parseContainer('[', ']', depth) { parseValue(depth + 1) }
                    '"' -> parseString()
                    't' -> consumeLiteral("true")
                    'f' -> consumeLiteral("false")
                    'n' -> consumeLiteral("null")
                    '-', in '0'..'9' -> parseNumber()
                    else -> false
                }
            }

        private fun parseString(): Boolean {
            if (!consume('"')) {
                return false
            }
            var closed = false
            var valid = true
            while (pos < text.length && valid && !closed) {
                val ch = text[pos++]
                when {
                    ch == '"' -> closed = true
                    ch == '\\' -> valid = parseEscape()
                    ch.code < CONTROL_CHAR_LIMIT -> valid = false
                }
            }
            return valid && closed
        }

        private fun parseEscape(): Boolean {
            if (atEnd) {
                return false
            }
            val esc = text[pos++]
            return when {
                esc in "\"\\/bfnrt" -> true
                esc == 'u' -> parseHexQuad()
                else -> false
            }
        }

        private fun parseHexQuad(): Boolean {
            if (pos + HEX_DIGITS > text.length) {
                return false
            }
            var ok = true
            repeat(HEX_DIGITS) {
                val hex = text[pos++]
                val isHex = hex in '0'..'9' || hex in 'a'..'f' || hex in 'A'..'F'
                ok = ok && isHex
            }
            return ok
        }

        private fun parseNumber(): Boolean {
            consume('-')
            val intOk = parseIntegerPart()
            val fracOk = intOk && (!consume('.') || consumeDigits())
            return fracOk && parseExponentPart()
        }

        private fun parseIntegerPart(): Boolean =
            when {
                atEnd -> false
                text[pos] == '0' -> {
                    pos++
                    true
                }
                text[pos] in '1'..'9' -> consumeDigits()
                else -> false
            }

        private fun parseExponentPart(): Boolean {
            val hasExp = !atEnd && (text[pos] == 'e' || text[pos] == 'E')
            if (!hasExp) {
                return true
            }
            pos++
            if (!atEnd && (text[pos] == '+' || text[pos] == '-')) {
                pos++
            }
            return consumeDigits()
        }

        private fun consumeDigits(): Boolean {
            val start = pos
            while (pos < text.length && text[pos] in '0'..'9') {
                pos++
            }
            return pos > start
        }

        private fun consume(expected: Char): Boolean {
            val match = pos < text.length && text[pos] == expected
            if (match) {
                pos++
            }
            return match
        }

        private fun consumeLiteral(literal: String): Boolean {
            val match = text.regionMatches(pos, literal, 0, literal.length)
            if (match) {
                pos += literal.length
            }
            return match
        }
    }
}
